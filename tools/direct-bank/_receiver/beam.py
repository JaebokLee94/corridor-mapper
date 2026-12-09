import torch
from torch import nn

def before(x,k):
    return torch.cat([x[:,:1].expand(-1,min(k,x.shape[1]),*x.shape[2:]),x[:,:-k]],1)

def support(p,r):
    # Ellipse support n.m + sqrt(r² - (t.(a-b))²)/2 for the upper normal n.
    # Center each frame to keep the statistic invariant to global translation.
    i,j=torch.triu_indices(p.shape[2],p.shape[2],1,device=p.device)
    alpha=torch.linspace(-1.3,1.3,15,device=p.device)
    n=torch.stack([alpha.sin(),alpha.cos()],1)
    tan=torch.stack([alpha.cos(),-alpha.sin()],1)
    m=(p[:,:,i]+p[:,:,j])*.5
    chord=p[:,:,i]-p[:,:,j]
    rr=r[...,:2]
    live=(rr>chord.norm(dim=-1,keepdim=True))[...,None]
    z=(m@n.T).unsqueeze(-2)+.5*(rr[...,None].square()-(chord@tan.T).square().unsqueeze(-2)).clamp_min(0).sqrt()
    count=live.sum(2).clamp_min(1)
    init=(z*live).sum(2)/count
    w=live/(1+((z-init.unsqueeze(2))/.65).square())
    mu=(w*z).sum(2)/w.sum(2).clamp_min(1e-4)
    dispersion=(torch.log1p(((z-mu.unsqueeze(2))/.65).square())*live).sum(2)/count
    valid=live.sum(2)>=2
    return n,mu,dispersion,valid

def features(p,s,e,h):
    side=torch.where(h.cos()<0,-1.,1.)
    p=p*torch.stack([side,torch.ones_like(side)],-1)[:,None,None]
    q=p.mean(2)
    rel=p-q.unsqueeze(2)
    r,d=s['r'],s['d']
    n,mu,spread,live=support(rel,r)
    count=e['count']
    def avg(a):return a.float().mean(-1)
    f=[torch.stack([avg(d)/15,avg(count)/4,avg(r[...,0])/60,avg(e['max'])/100,
        rel[...,0].square().mean(-1).sqrt()/6,rel[...,1].square().mean(-1).sqrt()/6,
        (rel[...,0]*rel[...,1]).mean(-1)/30,h.sin()[:,None].expand_as(q[...,0]),
        q[...,0]*0+1/p.shape[2]],-1)]
    delta=p.new_tensor([-4.,-2.,-1.,0.,1.,2.,4.])
    for k in [1,3,7,15]:
        a=q-before(q,k)
        delta_r=(r-before(r,k)).abs()
        seen=(r>0)&(before(r,k)>0)
        dr=delta_r*seen
        v=(d-before(d,k)).abs()
        dc=(count-before(count,k)).abs()
        first=dr[...,0]
        # Favor scan normals supported by both scans. Integrate over normals
        # to reduce false certainty for almost planar/missing echo branches.
        z=mu-before(mu,k)+(a@n.T).unsqueeze(2)
        penalty=.5*(spread+before(spread,k))
        ok=(live&before(live,k)).float()
        wt=(-6*penalty).softmax(-1)*ok
        off=z[...,None]+n[:,0,None]*delta
        like=(wt[...,None]/(1+(off/.7).square())).sum(-2)
        f.append(like.flatten(-2))
        scale=k**.5
        dx=(rel-before(rel,k)).norm(dim=-1)
        f.append(torch.stack([a[...,0]/scale,a[...,1]/scale,avg(dx)/scale,avg(v)/scale,
             v.square().mean(-1).sqrt()/scale,avg(first.clamp_max(5))/scale,
             avg(first.clamp_max(5).square()).sqrt()/scale,avg(dr.clamp_max(6).sum(-1))/scale,
             avg((dr>.8).float().sum(-1)),avg((dr>2).float().sum(-1)),
             avg(dc),avg(dc>0),avg((e['max']-before(e['max'],k)).abs().clamp_max(5))/scale,
             dc.amax(-1).clamp_max(2),avg((rel[...,0]-before(rel,k)[...,0]).abs())/scale,
             first.amax(-1).clamp_max(4)/scale],-1))
    return torch.cat(f,-1).clamp(-8,8)

class Filter(nn.Module):
    def __init__(self,width=96):
        super().__init__()
        self.embed=nn.Sequential(nn.Linear(129,96),nn.SiLU(),nn.LayerNorm(96))
        self.rec=nn.GRU(96,width,batch_first=True)
        self.head=nn.Sequential(nn.Linear(width,80),nn.SiLU(),nn.Linear(80,43))
        self.register_buffer('bins',torch.arange(-20.,21.))
    def forward(self,x):
        raw=self.head(self.rec(self.embed(x))[0])
        # Every displacement has a finite score. Re-evaluate all modes at
        # each prefix, avoiding irreversible pruning at weak observations.
        logits=raw[...,:41]
        correction=(logits.softmax(-1)*self.bins).sum(-1)
        return correction-correction[:,:1], logits, raw[...,41], raw[...,42]
