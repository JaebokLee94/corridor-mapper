from .echo_conv import EchoConv
import torch
from torch import nn
import torch.nn.functional as F
from .branches import grid, choose
from .hybrid import get_model

def residual(distance,echo):
    # Nearest measured rank per ellipse site. Clamp the residual only after
    # assignment. Missing paths provide no evidence, even near zero distance.
    z=distance.new_full(distance.shape,1e3)
    for rank in echo.unbind(-1):
        e=distance-rank[:,None]
        z=torch.where((e.abs()<z.abs()) & (rank[:,None]>0),e,z)
    return z

def evidence(p,r,frames,links,xy):
    # Related links share one of the two foci. Complexity per live echo with
    # S sites and K ranks is O(S*K*(2N-4+lags)), scratch chunked by frame.
    n=p.shape[2]
    i,j=torch.triu_indices(n,n,1,device=p.device)
    q=p.flatten(0,1);obs=r.flatten(0,1)
    ids=torch.arange(len(i),device=p.device)
    related=((i[:,None]==i)|(j[:,None]==j)|(i[:,None]==j)|(j[:,None]==i))&(ids[:,None]!=ids)
    adj=related.nonzero()[:,1].view(len(i),2*(n-2))[links]
    def rays(index):
        delta=xy[:,:,None]-q[index,None]
        z=delta.norm(dim=-1).clamp_min(.001)
        return z,delta/z[...,None]
    dist,unit=rays(frames)
    rows=torch.arange(len(frames),device=p.device)
    u,v=unit[rows,:,i[links]],unit[rows,:,j[links]]
    normal=F.normalize(u+v,dim=-1)
    # The residual gradient projected on this tangent vanishes for a second
    # link if that pair is also tangent to the same wall point.
    tangent=torch.stack([normal[...,1],-normal[...,0]],-1)
    slope=(unit*tangent[:,:,None]).sum(-1)
    def pair(z):return z[rows[:,None],:,i[adj]].transpose(1,2)+z[rows[:,None],:,j[adj]].transpose(1,2)
    h=pair(dist)
    slope=pair(slope).abs()
    sensor=obs[frames[:,None],adj]
    err=residual(h,sensor)
    live=(sensor[...,0]>0)[:,None]
    support=(1/(1+(slope/.12).square()))*live
    near=(1/(1+(err/.68).square()))*live
    first=h-sensor[:,None,:,0]
    def avg(z):return (support*z).sum(-1)/support.sum(-1).clamp_min(.1)
    more=[near.mean(-1),avg(near),(near*support).amax(-1),avg(err.clamp(-4,4)),
          avg(first.clamp(-3,3)),support.mean(-1),avg((first<-.3).float()),
          (near*(1/(1+(slope/.35).square()))).mean(-1)]
    del dist,unit,h,support,slope,near,err,first
    out=[]
    for lag in (1,3,7,15):
        valid=frames%p.shape[1]>=lag
        past=(frames-lag).clamp_min(0)
        a=obs[past,links]
        left,right=q[past,i[links]],q[past,j[links]]
        dx=xy-left[:,None];dy=xy-right[:,None]
        h=dx.norm(dim=-1)+dy.norm(dim=-1)
        un=F.normalize(F.normalize(dx,dim=-1)+F.normalize(dy,dim=-1),dim=-1)
        cross=(un*tangent).sum(-1).abs()
        e=residual(h,a)
        good=valid[:,None]&(a[:,:1]>0)
        out.extend([torch.where(good,z,0) for z in [e.clamp(-6,6)/2,
             1/(1+(e/.75).square()),cross*5,(h-a[:,:1]).clamp(-5,5)/3,
             (un*normal).sum(-1),((xy-(left+right)[:,None]*.5)*tangent).sum(-1).abs()/20]])
    return torch.stack(more+out,1).clamp(-6,6)

def extract(p,r,ids,rate=1):
    (t,j,k),x,y,ok,u=grid(p,r,ids)
    if rate>1:
        # Train-only uniform sampling to balance the two fleet sizes.
        sub=torch.rand(len(t),device=p.device)<1/rate
        t,j,k,x,y,ok,u=(z[sub] for z in (t,j,k,x,y,ok,u))
    if len(t):
        f=evidence(p,r,ids[t],j,torch.stack([x,y],-1))
        u=torch.cat([u,f],1)
    return (ids[t],j,k),x,y,ok,u

class Contact(nn.Module):
    def __init__(self):
        super().__init__()
        self.stem=nn.Sequential(EchoConv(52,48,1),nn.SiLU(),EchoConv(48,48,5,padding=2),nn.SiLU())
        self.blocks=nn.ModuleList([nn.Sequential(EchoConv(48,48,5,dilation=d,padding=2*d),nn.SiLU(),
                     EchoConv(48,48,1),nn.SiLU()) for d in (1,3,6)])
        self.output=nn.Sequential(EchoConv(96,32,1),nn.SiLU(),EchoConv(32,2,1))
    def forward(self,u):
        x=self.stem(u)
        for b in self.blocks:x=x+b(x)
        # Soft context competition across the entire ellipse, current echo only.
        context=x.amax(-1,keepdim=True).expand_as(x)
        return self.output(torch.cat([x,context],1))

class Attention(Contact):
    """Compare competing locations along the same ellipse using four heads.
    O(S²) attention work per live echo. Pool keys/values to 25 sites first.
    """
    def __init__(self):
        super().__init__()
        self.norm=nn.LayerNorm(48)
        self.heads=nn.Linear(48,3*48)
        self.merge=nn.Linear(48,48)
    def forward(self,u):
        x=self.stem(u)
        for b in self.blocks[:2]:x=x+b(x)
        z=self.heads(self.norm(x.transpose(1,2))).view(len(x),x.shape[-1],3,4,12)
        query,keys,val=z.permute(2,0,3,1,4).unbind(0)
        y=F.scaled_dot_product_attention(query,keys[:,:,::4],val[:,:,::4])
        y=self.merge(y.transpose(1,2).flatten(2)).transpose(1,2)
        x=x+y
        x=x+self.blocks[2](x)
        return self.output(torch.cat([x,x.amax(-1,True).expand_as(x)],1))

def run_model(m,u):
    return .5*(m(u)+m(u.flip(-1)).flip(-1))

def ensemble():
    # Fixed from the equal-fleet development comparison in pick_select.py.
    cnn=get_model(Contact,'pick')
    att=get_model(Attention,'pick-attention')
    return lambda z:.5*(cnn(z)+att(z))

def decision(s,x,y,ok,mode='xy'):
    # Density head and empirical hit-probability head. The latter learns the
    # 2-D score, including the transverse error of the estimated foci.
    z=s[:,0].masked_fill(~ok,-1e5)
    prob=z.softmax(-1)*ok
    box=F.avg_pool1d(prob[:,None],7,1,3)[:,0]*7
    if mode=='mass':rank=box
    elif mode=='xy':rank=s[:,1].sigmoid()
    elif mode=='mix':rank=(.3*box+.7*s[:,1].sigmoid())
    elif mode=='map':rank=prob
    elif mode=='mean':rank=-(x-(prob*x).sum(-1,True)).abs()
    else:raise ValueError(mode)
    k=rank.masked_fill(~ok,-1e6).argmax(-1,True)
    return torch.cat([a.gather(1,k) for a in [x,y]],1)

def rank5(s,x,y,ok):
    # Rank the first point by 2-D correctness. Suppress nearby mass and keep
    # four independent fallbacks, storing integrated 1-D posterior weights.
    best=decision(s,x,y,ok,'mix')
    left=(x-best[:,:1]).abs()>2.25
    prob=s[:,0].masked_fill(~ok,-1e5).softmax(-1)*ok
    mass=(prob*(~left)).sum(1,True)
    q,w=choose(s[:,0],x,y,ok&left)
    return torch.cat([best[:,None],q[:,:4]],1),torch.cat([mass,w[:,:4]*(1-mass)],1)

@torch.no_grad()
def propose(p,r):
    """Return [B,T,P,K,5,2] points and [B,T,P,K,5] posterior masses.
    Unsupported sites have weight zero. Budgets are per measured echo.
    """
    m=ensemble()
    xy=p.new_zeros((*r.shape,5,2));wt=p.new_zeros((*r.shape,5))
    for ids in torch.arange(len(p)*p.shape[1],device=p.device).split(64 if p.is_cuda else 4):
        ix,x,y,ok,u=extract(p,r,ids)
        if not len(x):continue
        q,w=rank5(run_model(m,u),x,y,ok)
        xy.flatten(0,1)[ix]=q
        wt.flatten(0,1)[ix]=w
    return xy,wt
