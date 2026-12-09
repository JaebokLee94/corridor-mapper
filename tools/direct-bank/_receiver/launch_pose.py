from . import load_weights, DEVICE
import torch
from torch import nn
from functools import lru_cache
from .rigid_features import direction

def inputs(p,s,h):
    n=p.shape[2]
    sign=direction(h)[:,None]
    a=(p[:,0]-p[:,0,:1])*sign
    i,j=torch.triu_indices(n,n,1,device=p.device)
    d,r=s['d'][:,0],s['r'][:,0]
    z=a.new_zeros(len(p),n,n,7)
    z[:,i,j]=z[:,j,i]=torch.cat([d[...,None],r],-1)
    d=z[...,0];r=z[...,1:]
    gap=((a[:,:,None]-a[:,None]).norm(dim=-1)-d).clamp(-2,2)
    features=[a/10,a.norm(dim=-1,keepdim=True)/10,h.sin()[:,None,None].expand(-1,n,1),
        (torch.arange(n,device=p.device)[None,:,None]==0).expand(len(a),-1,-1).float()]
    x=torch.cat(features,-1)
    pair=torch.cat([x[:,:,None].expand(-1,-1,n,-1),x[:,None].expand(-1,n,-1,-1),
        (d/10)[...,None],gap[...,None],r[...,:3]/50,(r[...,:1]>0).float()],-1)
    return pair,sign

class Graph(nn.Module):
    def __init__(self):
        super().__init__()
        self.edge=nn.Sequential(nn.Linear(16,64),nn.SiLU(),nn.Linear(64,48),nn.SiLU())
        self.site=nn.Sequential(nn.Linear(96,64),nn.SiLU(),nn.Dropout(.12),nn.Linear(64,2))
    def forward(self,x):
        h=self.edge(x).mean(2)
        q=self.site(torch.cat([h,h[:,:1].expand_as(h)],-1))
        return q-q[:,:1]

@lru_cache(None)
def restore(i):
    m=Graph().to(DEVICE)
    m.load_state_dict(load_weights(f'models/launch{i}.pt'))
    return m.eval()

@torch.no_grad()
def correct(p,s,h):
    x,sign=inputs(p,s,h)
    return torch.stack([restore(i)(x) for i in range(3)]).mean(0)*sign
