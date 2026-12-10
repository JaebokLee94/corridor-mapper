"""Measurement-driven shrinkage for longitudinal, lateral, and yaw proposals.

Inputs: receiver poses p[B,T,N,2], direct d[B,T,P], echo r[B,T,P,E] in m,
V1 starting heading h[B] and proposed world dx/dy [m], yaw [rad] delta[B,T,3].
Returns causal axis weights [B,T,3] in [0,1]. No clock, route, speed or map input.
Pair and echo summaries are O(B*T*P*E); all reductions pool vehicle IDs.
"""
from functools import lru_cache
import torch
from torch import nn

def axes(z,h):
    c,s=h.cos()[:,None],h.sin()[:,None]
    return torch.stack((z[...,0]*c+z[...,1]*s,-z[...,0]*s+z[...,1]*c),-1)

def lag(v,step):
    idx=(torch.arange(v.size(1),device=v.device)-step).clamp_min(0)
    return v.index_select(1,idx)

def features(p,d,r,h,delta):
    n=p.shape[2]
    c=p.mean(2,True); q=p-c
    local=axes(q.flatten(1,2),h).view_as(q)
    radius=local.square().sum(-1).mean(2).clamp_min(.1).sqrt()
    v=axes(delta[...,:2],h)
    yaw=delta[...,2]*radius
    i,j=torch.triu_indices(n,n,1,device=p.device)
    chord=local[:,:,i]-local[:,:,j]
    dist=chord.norm(dim=-1);u=chord/dist[...,None].clamp_min(.2)
    # Directional projection of pair-length changes on V1's initial axes.
    xx=u[...,0].square()-u[...,1].square()
    xy=2*u[...,0]*u[...,1]
    residual=d-dist
    echo=r[...,0]
    ok=echo>0
    avg=lambda x:x.mean(-1)
    def maskmean(x,mask):return (x*mask).sum(-1)/mask.sum(-1).clamp_min(1)
    z=[v[...,0]/2,v[...,1]/2,yaw/2,delta[...,2],radius/10,
       avg(residual)/.7,avg(residual.abs())/.7,avg(xx),avg(xy),avg(ok.float()),
       maskmean(echo-d,ok)/35,avg((r>0).float().sum(-1))/3]
    for dd,ee,mode in ((lag(d,1),lag(echo,1),'one'),(lag(d,4),lag(echo,4),'four'),(d[:,:1],echo[:,:1],'init')):
        diff=d-dd;both=ok&(ee>0); dr=echo-ee
        scale=1 if mode=='one' else 2 if mode=='four' else 8
        z.extend([avg(diff)/scale,avg(diff.abs())/scale,avg(xx*diff)/scale,avg(xy*diff)/scale,
                  maskmean(dr,both)/(scale*2),maskmean(dr.abs(),both)/(scale*2)])
    return torch.asinh(torch.stack(z,-1))

class Gain(nn.Module):
    def __init__(self,dim,width):
        super().__init__()
        self.net=(nn.Sequential(nn.Linear(dim,width),nn.SiLU(),nn.Linear(width,3))
                  if width else nn.Sequential(nn.Linear(dim,3)))
    def forward(self,x):return self.net(x).sigmoid()

@lru_cache(None)
def load(device):
    if __package__:
        from . import load_weights
        ck=load_weights('models/robust-gain.pt')
    else:
        ck=torch.load('robust-gain.pt',weights_only=True,map_location='cpu')
    model=Gain(ck['dim'],ck['width'])
    model.load_state_dict(ck['state'])
    return model.to(device).eval()

@torch.inference_mode()
def weights(p,d,r,h,delta):
    return load(str(p.device))(features(p,d,r,h,delta))
