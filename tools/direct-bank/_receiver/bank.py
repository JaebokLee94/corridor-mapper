from . import load_weights, DEVICE
import math
import torch
from torch import nn
from functools import lru_cache
from .beam import before
from .net import stress_refine
from .expert import resume
from .rigid_features import direction

K=72

def rotate(a,c,s):
    x,y=a.unbind(-1)
    return torch.stack([c*x-s*y,s*x+c*y],-1)

def init_shape(d,n):
    """Classical MDS, followed by 10 damped GN steps at t0. O(B*N^3)."""
    i,j=torch.triu_indices(n,n,1,device=d.device)
    m=d.new_zeros(len(d),n,n);m[:,i,j]=m[:,j,i]=d.square()
    g=m-m.mean(1,True);g=-.5*(g-g.mean(2,True))
    v,U=torch.linalg.eigh(g)
    a=U[:,:,-2:]*v[:,None,-2:].clamp_min(0).sqrt()
    a=stress_refine(a[:,None],d[:,None],.04,10)[:,0]
    a=a-a[:,:1]
    # Intrinsic chart: farthest from V1 along +u, greatest normal offset along +v.
    # Both signs and every rotation are retained regardless of this choice.
    b=torch.arange(len(a),device=d.device)
    u=nn.functional.normalize(a[b,a.square().sum(-1).argmax(1)],dim=-1)
    z=rotate(a,u[:,:1],-u[:,1:])
    sign=z[b,z[:,:,1].abs().argmax(1),1].sign()
    z[:,:,1]*=torch.where(sign==0,1.,sign)[:,None]
    return z

def matrices(device):
    t=torch.arange(K,device=device)*2*math.pi/K
    s,c=t.sin(),t.cos()
    return torch.cat([torch.stack([c,s,-a*s,a*c],1) for a in (1,-1)])

def features(p,s,e,h):
    # Node statistics are exchangeable except for the observed V1. Each
    # history operator ends at the packet being reported.
    b,t,n,_=p.shape
    sg=direction(h)[:,None,None]
    z=(p-p[:,:1,:1])*sg
    a=z-z.mean(2,True)
    r,d=s['r'],s['d']
    q=init_shape(d[:,0],n)
    i,j=torch.triu_indices(n,n,1,device=p.device)
    adj=nn.functional.one_hot(i,n)+nn.functional.one_hot(j,n)
    adj=adj.float()/(n-1)
    def pool(v):return adj.T@v
    def prior(x):return x[:,0:1].expand(-1,t,-1,-1)
    first=r[...,0];live=first>0
    avg=torch.where(live,first,0).sum(2,True)/live.sum(2,True).clamp_min(1)
    edge=[d/12,(first-avg)*live/8,first/55,e['count']/3,e['max']/70,live.float(),
        (d-d[:,:1]).asinh(),((first-first[:,:1])*live*live[:,:1]).asinh()]
    for k in [1,4,12]:
        de=d-before(d,k)
        dr=(first-before(first,k))*live*before(live,k)
        edge.extend([de.asinh(),dr.asinh(),de.abs().asinh(),dr.abs().asinh(),
            (e['count']-before(e['count'],k)).abs()/2])
    f=torch.stack(edge,-1)
    x=pool(f)
    # Per-node distances to the measured anchor vehicle do not require a layout.
    root=f.new_zeros(b,t,n,8);root[:,:,1:]=f[:,:,:n-1,:8]
    q0=q[:,None].expand(-1,t,-1,-1)/10
    rel=z-z[:,:,:1]
    obs=[q0,a/8,rel/12,prior(rel)/12,prior(a)/8,x,root,prior(x[...,:6]),
          (rel-prior(rel)).asinh(),h.sin()[:,None,None,None].expand(-1,t,n,1)]
    for k in (1,4,12):
        obs.extend([(a-before(a,k)).asinh(),(z-before(z,k)).asinh()])
    f=torch.cat(obs,-1).clamp(-9,9)
    assert torch.isfinite(f).all()
    return f,q,z,sg

def duplicates(s,e):
    return ((s['d']==before(s['d'],1)).all(2)&(s['r']==before(s['r'],1)).all((2,3))&
            (e['max']==before(e['max'],1)).all(2)&(e['count']==before(e['count'],1)).all(2))

class Decide(nn.Module):
    """Posterior logits for all O(2) branches. A shared node GRU preserves
    packet order, followed by symmetric pooling and a causal context GRU.
    Per-branch pose corrections are affine in the candidate rotation matrix.
    Memory O(B*T*(N*width+H)), without copying full histories per branch.
    """
    def __init__(self,dim,kind):
        super().__init__();self.kind=kind
        self.node=nn.Sequential(nn.Linear(dim,56),nn.LayerNorm(56),nn.SiLU(),nn.Linear(56,40))
        self.memory=nn.GRU(40,40,batch_first=True)
        self.embed=nn.Sequential(nn.Linear(120,80),nn.LayerNorm(80),nn.SiLU(),nn.Dropout(.12))
        self.gru=nn.GRU(80,80,batch_first=True)
        self.branch=nn.Sequential(nn.Linear(160,80),nn.SiLU(),nn.Linear(80,10))
        self.pose=nn.Sequential(nn.Linear(160,80),nn.SiLU(),nn.Dropout(.10),nn.Linear(80,15))
    def forward(self,x,readout='map'):
        b,t,n,_=x.shape
        u=self.node(x)
        v,_=self.memory(u.transpose(1,2).reshape(b*n,t,40))
        v=v.view(b,n,t,40).transpose(1,2)
        pool=self.embed(torch.cat([v.mean(2),v[:,:,0],(v*x[...,:1]).mean(2)],-1))
        ctx,_=self.gru(pool)
        x=torch.cat([pool,ctx],-1)
        # First two circular harmonics model multimodal angle likelihoods
        # independently for each parity. All scores are updated on every scan.
        table=matrices(x.device);c,s=table[:K,0],table[:K,1]
        basis=torch.stack([c,s,c*c-s*s,2*c*s,torch.ones_like(c)],0)
        logits=(self.branch(x).reshape(b,t,2,5)@basis).flatten(2)
        if self.kind=='prefix':
            logits=logits.cumsum(1)/torch.arange(1,t+1,device=x.device).sqrt()[None,:,None]
        prob=logits.softmax(-1)
        top=logits.argmax(-1)
        mix=prob@table
        action=table[top]
        if readout=='soft':action=mix
        elif readout=='fixed':action=action[:,:1].expand_as(action)
        elif readout=='null':action=torch.zeros_like(action)
        elif readout=='switch':
            mass=prob.reshape(b,t,2,K).sum(-1)
            side=mass.argmax(-1)
            mode=logits.view(b,t,2,K).argmax(-1).gather(-1,side[...,None])[...,0]
            action=table[mode+side*K]
        elif readout!='map':raise ValueError(readout)
        if self.training:action=mix+(action-mix).detach()
        a=self.pose(x).view(b,t,5,3)
        if self.kind=='control':action=action*0
        d=a[:,:,0]+(action[...,None]*a[:,:,1:]).sum(2)
        return logits,d

@lru_cache(None)
def restore(tag):
    u=load_weights('models/'+tag+'.pt')
    m=Decide(u['dim'],u['kind']).to(DEVICE);m.load_state_dict(u['net'])
    return m.eval()

def apply(p,s,e,h,q,delta,logits,gain,first):
    # A small change of global translation and orientation per current scan.
    # First scan has a hard V1 anchor and is never revised retrospectively.
    sg=direction(h)[:,None]
    ctr=p.mean(2,True)
    d=delta*delta.new_tensor(gain)
    yaw=.1*d[...,2:3]*sg[:,:,:1]
    out=ctr+rotate(p-ctr,yaw.cos(),yaw.sin())+(sg*d[...,:2])[:,:,None]
    out[:,0]=p[:,0]
    if first:
        i=logits[:,0].argmax(-1)
        chosen=q@matrices(q.device)[i].reshape(-1,2,2)
        out[:,0]=s['anchor'][:,None]+chosen*sg
    return resume(out,duplicates(s,e))

@torch.no_grad()
def estimate(p,s,e,h,choice,mode=None):
    tags,action,gain,first=choice
    f,q,_,_=features(p,s,e,h)
    pairs=[restore(tag)(f,mode or action) for tag in tags]
    logits,d=[torch.stack(a,0).mean(0) for a in zip(*pairs)]
    return apply(p,s,e,h,q,d,logits,gain,first),logits,q
