"""Single-packet orientation/handedness around V1, then causal pose transfer.

t0_inputs reads only first p,d,r,h. For squared error, the best orthogonal
transform of the V1-anchored estimated shape q maximizes
A*cos(theta)+B*sin(theta) where A=mean(q·y), B=mean(cross(q,y)).
The network estimates these moments for each parity in V1's heading axes.
Translations and distances are in metres, angles in radians. No layout input.
"""
import torch
from torch import nn
if __package__:
    from .motion_model import rotate
else:
    from shared_runtime._receiver.motion_model import rotate

def moments(q,y):
    dot=(q*y).sum(-1).mean(1)
    cross=(q[...,0]*y[...,1]-q[...,1]*y[...,0]).mean(1)
    return torch.stack((dot,cross),-1)

def nominal(q,y):
    rev=q*q.new_tensor([1.,-1.])
    scale=q.square().sum(-1).mean(1).clamp_min(.15)
    return torch.stack((moments(q,y),moments(rev,y)),1)/scale[:,None,None]

def t0_inputs(p,d,r,h):
    """Return O(P) features invariant to world translation and rotation."""
    q=rotate(p[:,0]-p[:,0,:1],-h[:,None])
    i,j=torch.triu_indices(q.size(1),q.size(1),1,device=q.device)
    a,b=q[:,i],q[:,j];mid=.5*(a+b);chord=a-b
    unit=chord/chord.norm(dim=-1,keepdim=True).clamp_min(.01)
    echo=r[:,0];direct=d[:,0]
    u,v=unit.unbind(-1)
    anchor=(i==0).expand_as(direct)
    hard=torch.cat([mid/10,chord.norm(dim=-1,keepdim=True)/15,
      (u*u-v*v)[...,None],(2*u*v)[...,None],anchor[...,None],direct[...,None]/14],-1)
    observed=echo>0
    returns=torch.cat([observed.float(),echo/45,(echo-direct[...,None]).clamp_min(0)/30],-1)
    return torch.asinh(torch.cat((hard,returns),-1)),nominal(q,q)

class Orientation(nn.Module):
    def __init__(self,features):
        super().__init__()
        self.embed=nn.Sequential(nn.Linear(features,48),nn.SiLU(),nn.Linear(48,32),nn.SiLU())
        self.decode=nn.Sequential(nn.Linear(96+4,48),nn.SiLU(),nn.Linear(48,4))
        nn.init.zeros_(self.decode[-1].weight);nn.init.zeros_(self.decode[-1].bias)
    def forward(self,x,mask,prior,mode):
        if mode!='full':
            x=x.clone()
            x[...,7:]=0
            if mode=='pose':x[...,6]=0
        v=self.embed(x)
        den=mask.sum(1,True).clamp_min(1)
        avg=(v*mask[...,None]).sum(1)/den
        sq=(v.square()*mask[...,None]).sum(1)/den
        high=v.masked_fill(~mask[...,None],-1e4).amax(1)
        return self.decode(torch.cat([avg,sq.clamp_min(1e-10).sqrt(),high,prior.flatten(1)],1)).view(-1,2,2)

def choose(conf,mirror):
    mag=conf.norm(dim=-1)
    negative=(mag[:,1]>mag[:,0]) if mirror else torch.zeros_like(mag[:,0],dtype=torch.bool)
    pair=torch.where(negative[:,None],conf[:,1],conf[:,0])
    return torch.atan2(pair[:,1],pair[:,0]),negative

def transfer(p,d,h,angle,negative,transport,decay):
    """Apply one t0 decision per scene. No later chirality switch. The centre
    mode preserves all centroid displacements exactly. In anchor mode the
    entire V1 trajectory stays unchanged. Both preserve every pair distance.
    """
    c=p.mean(2,True);anchor=p[:,:,:1]
    if decay:
        spread=(d-d[:,:1]).square().mean(2).sqrt().cummax(1).values
        weight=1/(1+(spread/decay).square())
    else:weight=torch.ones_like(d[...,0])
    turn=angle[:,None]*weight
    def transform(v,theta):
        q=rotate(v,-h[:,None,None])
        sign=torch.where(negative,-1.,1.)
        q=torch.stack([q[...,0],q[...,1]*sign[:,None,None]],-1)
        return rotate(q,h[:,None,None]+theta[:,:,None])
    first=anchor[:,:1]+transform(p[:,:1]-anchor[:,:1],angle[:,None])
    if transport=='anchor':
        out=anchor+transform(p-anchor,turn)
    elif transport=='centre':
        offset=first.mean(2,True)-c[:,:1]
        out=c+offset+transform(p-c,turn)
    else:raise ValueError(transport)
    return torch.cat((first,out[:,1:]),1)

def predict(p,d,r,h,net,config):
    x,prior=t0_inputs(p,d,r,h)
    valid=torch.ones_like(x[...,0],dtype=torch.bool)
    coeff=prior+config['gain']*net(x,valid,prior,config['mode'])
    angle,negative=choose(coeff,config['mirror'])
    return transfer(p,d,h,angle,negative,config['transport'],config['decay'])
