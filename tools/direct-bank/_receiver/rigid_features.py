import torch
from .rigid import edges, solve

def direction(h):
    a=torch.where(h.cos()<0,-1.,1.)
    return torch.stack((a,torch.ones_like(a)),1)

@torch.no_grad()
def features(p,r,h):
    p=p*direction(h)[:,None,None]
    c=p.mean(2)
    rel=p-c[:,:,None]
    z,prev=edges(p,r,True,1.2)
    # The signless normal matrix quantifies which translations and angular
    # corrections are constrained. Link residuals are signed in the V1 chart.
    H=z[...,:3]
    rhs=z[...,6]
    x=H.diagonal(dim1=-1,dim2=-2).clamp_min(0)
    H=H/(x[...,None,:]+.1).sqrt()/(x[...,None]+.1).sqrt()
    g=rhs/(x+.1).sqrt()
    lag=prev
    dc=(c[:,:,None]-c[:,lag])
    dy=rel[:,:,None]-rel[:,lag]
    geometric=torch.cat([H.flatten(-2),g,x.log1p(),dc.asinh(),dy.square().mean(3).sqrt()],-1)
    obs=torch.cat([rel.square().mean(2).sqrt()/5,(rel[...,0]*rel[...,1]).mean(2,True)/25,
        rel[:,:,0]/8,h.sin()[:,None,None].expand(-1,p.shape[1],1),
        rel.new_full((*p.shape[:2],1),1/p.shape[2])],-1)
    delta=solve((z,prev),1.,.85)
    return torch.cat([geometric.flatten(2),obs,delta],-1).clamp(-8,8)
