from . import load_weights, DEVICE
import torch
from torch import nn
from functools import lru_cache
from . import lag
from . import travel
from .beam import before

LAGS=(1,3,7,15)

A=11

def signed(p,h):
    sign=torch.stack([torch.where(h.cos()<0,-1.,1.),torch.ones_like(h)],-1)
    return p*sign[:,None,None],sign

def cross(a,b):return a[...,0]*b[...,1]-a[...,1]*b[...,0]

def turn(x,angle):
    return x*angle.cos()[...,None,None]+torch.stack([-x[...,1],x[...,0]],-1)*angle.sin()[...,None,None]

def correspond(p,s,h):
    """Marginalize latent past echo ranks for each possible current contact.
    For a convex ellipse with support matrix M, q(n) = mid + M n/sqrt(n'Mn).
    Each such contact is transformed about the fleet centroid. Linearize its
    two-focus range to earlier scans in (dx,dy,8*dtheta). Accumulate the
    normal equations separately by lag and angular hypothesis. O(BTPAKL)
    operations, O(BTPAK) temporary memory for K previous echoes, L lags.
    """
    z,sign=signed(p,h)
    c=z.mean(2,True)
    n=z.shape[2];i,j=torch.triu_indices(n,n,1,device=z.device)
    a=z[:,:,i];b=z[:,:,j]
    phi=torch.linspace(-1.32,1.32,A,device=z.device)
    normals=torch.stack([phi.sin(),phi.cos()],-1)
    rr=s['r'][...,0]
    span=a-b;half=span*.5
    b2=.25*rr.square()-half.square().sum(-1)
    Mn=b2[...,None,None]*normals+(half@normals.T)[...,None]*half[...,None,:]
    support=(Mn*normals).sum(-1).clamp_min(.01).sqrt()
    q=(a+b)[...,None,:]*.5+Mn/support[...,None]
    radial=(q-c.unsqueeze(-2))/8
    direction=(q*normals).sum(-1)
    live=(b2>0)[...,None]
    # Downweight normals on which other vehicle pairs disagree. No wall is supplied.
    mu=(direction*live).sum(2,True)/live.sum(2,True).clamp_min(1)
    prior=live.float()/(1+((direction-mu)/2.5).square())
    rows=[]
    for k in LAGS:
        u=q-before(a,k).unsqueeze(-2)
        v=q-before(b,k).unsqueeze(-2)
        du=u.norm(dim=-1).clamp_min(.01);dv=v.norm(dim=-1).clamp_min(.01)
        g=u/du[...,None]+v/dv[...,None]
        tangent=cross(g,normals)
        old=before(s['r'],k)
        gap=(du+dv)[...,None]-old.unsqueeze(-2)
        like=(old.unsqueeze(-2)>0)/(1+(gap/1.35).square())
        total=like.sum(-1)
        error=(gap.clamp(-6,6)*like).sum(-1)/total.clamp_min(.01)
        w=prior*(total/(.5+total))/(1+(tangent/.22).square())
        w=w/(1+(error/1.65).square())
        J=torch.cat([g,cross(radial,g)[...,None]],-1)
        val=torch.cat([J,error[...,None]],-1)
        # Outer products give the sufficient statistics needed for a
        # differentiable M-step. Normalize by number of links, not echo count.
        gram=val.transpose(2,3).transpose(-1,-2)@(val*w[...,None]).transpose(2,3)/len(i)
        r,t=torch.triu_indices(4,4,device=z.device)
        density=torch.stack([w.mean(2),prior.mean(2),(total>.5).float().mean(2),
           (w*error.abs()).mean(2), (w*tangent).mean(2)],-1)
        rows.append(torch.cat([gram[...,r,t],density],-1))
    return torch.stack(rows,2)

def features(p,s,e,h):
    obs=lag.descriptors(p,s,e,h)
    return torch.cat([obs,travel.cues(s,e)],-1),correspond(p,s,h)

def unpack(r):
    # Flattened upper triangle [xx,xy,xa,xe,yy,ya,ye,aa,ae,ee].
    h=r[...,[0,1,2,1,4,5,2,5,7]].unflatten(-1,(3,3))
    return h,r[...,[3,6,8]]

class Assimilate(nn.Module):
    def __init__(self,mode='joint'):
        super().__init__()
        self.mode=mode
        self.embed=nn.Sequential(nn.Linear(297,112),nn.LayerNorm(112),nn.SiLU(),nn.Dropout(.12))
        self.evidence=nn.Sequential(nn.Linear(15,32),nn.SiLU(),nn.Linear(32,16),nn.SiLU())
        self.gru=nn.GRU(112+16*4,96,batch_first=True)
        self.q=nn.Linear(96,4*16)
        self.fc=nn.Sequential(nn.Linear(96,72),nn.SiLU(),nn.Linear(72,10))
        self.scale=nn.Parameter(torch.tensor(-.2))
    def forward(self,x,r):
        if self.mode=='sensor':r=torch.zeros_like(r)
        emb=self.evidence(r)
        hidden=self.gru(torch.cat([self.embed(x),emb.mean(3).flatten(2)],-1))[0]
        prior=self.fc(hidden)
        # Joint state = absolute bias + free signed cumulative residual.
        value=prior[...,:3]
        if self.mode!='local':
            step=prior[...,3:6].cumsum(1)
            value=value+(step-step[:,:1])*.20
        if self.mode=='sensor':return value
        H,g=unpack(r)
        local=(self.q(hidden).unflatten(-1,(4,16)).unsqueeze(-2)*emb).sum(-1)
        # Each new state changes the latent correspondence probabilities.
        # Relative transform includes the correction of the earlier scan only.
        prev=torch.stack([before(value,k) for k in LAGS],2).unsqueeze(3)
        keep=prior[...,6:9].sigmoid()*.9+.1
        corr=value
        for _ in range(2):
            shift=corr[:,:,None,None]-prev
            curvature=(H@shift.unsqueeze(-1)).squeeze(-1)
            energy=((curvature+2*g)*shift).sum(-1)+r[...,9]
            score=local-1.6*energy.clamp(0,8)+torch.log(.003+r[...,10])
            alpha=score.flatten(2).softmax(-1).view_as(score)
            lhs=(H*alpha[...,None,None]).sum((2,3))+torch.diag_embed(keep)
            rhs=(alpha[...,None]*(g+curvature)).sum((2,3))+keep*(corr-value)
            corr=corr-torch.linalg.solve_ex(lhs,rhs[...,None])[0].squeeze(-1)*torch.sigmoid(self.scale+prior[...,9:10])
        return corr

def apply(p,h,d):
    z,sig=signed(p,h)
    center=z.mean(2,True)
    theta=d[...,2]/8
    q=turn(z-center,theta)+center+d[...,:2].unsqueeze(2)
    q[:,0]=q[:,0]+(z[:,0,:1]-q[:,0,:1]).clone()
    q[:,0,0]=z[:,0,0]
    return q*sig[:,None,None]

@lru_cache(None)
def restore(name):
    ck=load_weights('models/'+name+'.pt')
    model=Assimilate(ck['mode']).to(DEVICE)
    model.load_state_dict(ck['weights'])
    return model.eval()

@torch.no_grad()
def correct(p,s,e,h,models=('sejoint',),gain=1.):
    out=[]
    for ix in torch.arange(len(h),device=h.device).split(12):
        a,b=[{key:v[ix] for key,v in data.items()} for data in (s,e)]
        x,r=features(p[ix],a,b,h[ix])
        d=torch.stack([restore(m)(x,r) for m in models]).mean(0)
        out.append(apply(p[ix],h[ix],d*gain))
    return torch.cat(out)
