"""Conditional height distribution from associated reflection candidates.

poses [B,T,N,2] and echo [B,T,P,6] are in metres. A current map may use
the whole observed prefix. Each proposal casts a locally tangent vote for a
wall offset. Each original echo distributes its mass across possible contacts.
Peak temporary memory scales with the observed contacts, not B*T*P*501.
"""
import torch
from torch import nn
from torch.nn import functional as F
try:
    from . import pick
except ImportError:
    import pick

def evidence(p,r,wall,proposals=None):
    valid=wall[...,0].isfinite()
    # The grid origin also defines coordinates of unsupported internal columns.
    origin=p[...,0].amin((1,2))*.5+p[...,0].amax((1,2))*.5-125.
    y=wall[...,1].nan_to_num()
    xy,prob=pick.propose(p,r) if proposals is None else proposals
    b,t,link,rank,site=(prob>1e-5).nonzero(as_tuple=True)
    xy=xy[b,t,link,rank,site]
    weight=prob[b,t,link,rank,site]
    i,j=torch.triu_indices(p.shape[2],p.shape[2],1,device=p.device)
    direction=F.normalize(xy-p[b,t,i[link]],dim=-1)+F.normalize(xy-p[b,t,j[link]],dim=-1)
    slope=(-direction[:,0]/direction[:,1].clamp_min(.05)).clamp(-4,4)
    u=(xy[:,0]-origin[b])*2
    # Sample wall-normal offsets; lateral uncertainty increases for oblique contact.
    bins=torch.linspace(-8,8,17,device=p.device)
    out=y.new_zeros(len(p)*501,21)
    for sel in torch.arange(len(b),device=p.device).split(8192):
        for off in (-3,-1,0,1,3):
            c=(u[sel].round().long()+off).clamp(0,500)
            dx=.5*(c-u[sel])
            s=slope[sel]
            dy=xy[sel,1]+s*dx-y[b[sel],c]
            amplitude=weight[sel]*torch.exp(-.5*(dx/1.1).square())*valid[b[sel],c]
            sd=(.55**2*(1+s.square())+(.28*dx).square()).sqrt()
            hist=torch.exp(-.5*((bins-dy[:,None])/sd[:,None]).square())/sd[:,None]
            stats=torch.stack([torch.ones_like(s),s.abs()/4,(rank[sel]>0).float(),(site[sel]==0).float()],1)
            out.index_add_(0,b[sel]*501+c,amplitude[:,None]*torch.cat([hist,stats],1))
    out=out.reshape(len(p),501,-1)
    mass=out[:,:,17:18]
    normalized=out/(mass+.5)
    slope_key=[]
    for shift in (1,3,8):
        for offset in (-shift,shift):
            use=valid.roll(offset,1)&valid
            slope_key.append(torch.where(use,(y.roll(offset,1)-y)/shift,0).clamp(-3,3))
    count=mass.log1p()/4
    return torch.cat([normalized,count,torch.stack(slope_key,-1)],-1)*valid[...,None]

class Height(nn.Module):
    def __init__(self):
        super().__init__()
        self.model=nn.Sequential(nn.Conv1d(28,32,1),nn.SiLU(),nn.Conv1d(32,32,5,padding=2),nn.SiLU(),
            nn.Conv1d(32,24,5,dilation=3,padding=6),nn.SiLU(),nn.Conv1d(24,2,1))
    def forward(self,x):
        def decode(z):return self.model(z.transpose(1,2)).transpose(1,2)
        flip=x.flip(1)
        flip=torch.cat([flip[:,:,:22],flip[:,:,22:].unflatten(-1,(3,2)).flip(-1).flatten(-2)],-1)
        a,b=(.5*(decode(x)+decode(flip).flip(1))).unbind(-1)
        return 7*torch.tanh(a),.45+F.softplus(b)

def apply(p,r,wall,model,gain,proposals=None):
    if not gain:return wall
    features=evidence(p,r,wall,proposals)
    delta,_=model(features)
    return torch.stack([wall[:,:,0],wall[:,:,1]+gain*delta],-1)
