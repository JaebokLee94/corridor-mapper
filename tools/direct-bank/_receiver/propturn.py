"""Estimate changes of fleet centre and yaw relative to the observed starting formation.
Only measured ranges and causal baseline estimates enter features. For deforming
formations the proper least-squares rotation about the centroid defines yaw.
"""
import torch
from torch import nn
if __package__:
    from . import proplink
else:
    import proplink

def angle(p):
    q=p-p.mean(2,keepdim=True)
    a=q[:,:1]
    cross=(a[...,0]*q[...,1]-a[...,1]*q[...,0]).sum(2)
    dot=(a*q).sum((-1,-2))
    return torch.atan2(cross,dot)

def features(p,d,r,h):
    lk,ctx=proplink.encode(p,d,r,h)
    q=proplink.rotate(p-p.mean(2,keepdim=True),-h[:,None,None])
    theta=angle(p)
    changes=[torch.stack([theta.sin(),theta.cos()],-1),q[:,:,0]/9]
    # Azimuth and eccentricity of the measured/estimated shape. The reference
    # vehicle fixes identity; no coordinate of another vehicle is supplied.
    for k in (0,1,5,15):
        v=q if k==0 else proplink.lag(q,k)
        xx,yy=v.unbind(-1)
        C=(xx.square()-yy.square()).mean(2)
        S=(2*xx*yy).mean(2);scale=v.square().sum(-1).mean(2).clamp_min(.1)
        changes.extend([torch.stack([C/scale,S/scale],-1)])
        if k:
            z=theta-proplink.lag(theta,k)
            changes.extend([torch.stack([z.sin(),1-z.cos()],-1)])
    return torch.cat([lk.mean(2),lk.std(2,unbiased=False),lk.amax(2),ctx,*changes],-1)

class Turn(nn.Module):
    def __init__(self,dim):
        super().__init__()
        self.embed=nn.Sequential(nn.Linear(dim,64),nn.LayerNorm(64),nn.SiLU())
        self.gru=nn.GRU(64,64,batch_first=True)
        self.read=nn.Linear(64,3)
        nn.init.zeros_(self.read.weight);nn.init.zeros_(self.read.bias)
    def forward(self,x,h):
        raw=self.read(self.gru(self.embed(x))[0]).tanh()*x.new_tensor([16.,9.,1.6])
        xy=proplink.rotate(raw[...,:2],h[:,None])
        out=torch.cat([xy,raw[...,2:]],-1)
        return torch.cat([out[:,:1]*0,out[:,1:]],1)
