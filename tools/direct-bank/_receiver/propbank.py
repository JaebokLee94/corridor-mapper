"""Nine one-step formation pose forecasts; float32 metres and radians.

Index j in each output predicts frame j+1. Generating a candidate uses only
poses and measured ranges through j. Only the posterior sees the new ranges.
One model and the same nine branches cover both fleet sizes and all routes.
"""
import torch
from torch import nn
from torch.nn import functional as F
if __package__:
    from . import load_weights,motion_model
else:
    from shared_runtime._receiver import load_weights,motion_model

def baseline(p):
    """Zero-correction hypothesis, same frozen FIR prediction used in the old 9."""
    b=[]
    for k in (1,2,4,8,12):
        v=(p-motion_model.lag(p,k))/k
        b.extend([v,v/(1+v.square().sum(-1,True)).sqrt()])
    return p+torch.stack(b,-1)@load_weights('models/filter.pt').to(p.device)

def act(p,z):
    """Transform each fleet rigidly by world XY shifts and yaw around its centre."""
    c=p.mean(-2,True)
    return c+motion_model.rotate(p-c,z[...,2,None])+z[...,None,:2]

def innovation(p,d,r,h):
    """Packet j+1 innovations with known pair ordering, no pose at j+1.

    Relative motion of a rigid fleet leaves direct distances invariant.
    Pairwise range changes capture its deformation. Echo differences convey
    external information, resolved along prior estimated relative coordinates.
    """
    n=p.size(2)
    i,j=torch.triu_indices(n,n,1,device=p.device)
    rel=motion_model.rotate(p[:,:-1]-p[:,:-1].mean(2,True),-h[:,None,None])
    chord=rel[:,:,i]-rel[:,:,j]
    normal=chord/chord.norm(dim=-1,keepdim=True).clamp_min(.05)
    centre=(rel[:,:,i]+rel[:,:,j])*.5
    dr=d[:,1:]-d[:,:-1]
    e0,e1=r[:,:-1,...,0],r[:,1:,...,0]
    valid=(e0>0)&(e1>0)
    den=valid.sum(2,True).clamp_min(1)
    de=(e1-e0).clamp(-12,12)*valid
    accum=lambda x:x.sum(2,keepdim=True)/den
    parts=[dr.mean(2,True),dr.abs().mean(2,True),dr.std(2,unbiased=False,keepdim=True),
           (normal*dr[...,None]).mean(2),(normal.square()*dr[...,None]).mean(2),
           accum(de),accum(de.abs()),accum(de.square()).sqrt(),accum(de*dr),
           (centre*de[...,None]).sum(2)/den/8,(normal.square()*de[...,None]).sum(2)/den,
           valid.float().mean(2,True),r[:,1:].gt(0).sum(3).float().mean(2,True)/3]
    return torch.asinh(torch.cat(parts,-1))

class ProposalNet(nn.Module):
    def __init__(self,mode):
        super().__init__()
        if mode not in ('wta','covariance'):raise ValueError('Unknown hypothesis generator')
        self.mode=mode
        self.embed=nn.Sequential(nn.Linear(122,64),nn.LayerNorm(64),nn.SiLU())
        self.state=nn.GRU(64,56,batch_first=True)
        self.offset=nn.Linear(56,24 if mode=='wta' else 9)
        self.prior_logits=nn.Linear(56,9)
        self.measure=nn.Sequential(nn.Linear(56+17,48),nn.SiLU(),nn.Linear(48,9))
        self.register_buffer('scale',torch.tensor([4.,2.,.16]))
        self.register_buffer('corners',torch.cartesian_prod(*([torch.tensor([-1.,1.])]*3)))
        nn.init.normal_(self.offset.weight,std=.001)
        nn.init.zeros_(self.offset.bias)
        nn.init.zeros_(self.measure[-1].bias)
    def generate(self,x):
        state=self.state(self.embed(x))[0]
        raw=self.offset(state)
        if self.mode=='wta':
            delta=raw.unflatten(-1,(8,3))*self.scale
            cov=None
        else:
            mean=raw[...,:3]
            diag=F.softplus(raw[...,3:6])+.05
            zeros=diag[...,0]*0
            a,b,c=diag.unbind(-1)
            ab,ac,bc=raw[...,6:].unbind(-1)
            chol=torch.stack([a,zeros,zeros,ab,b,zeros,ac,bc,c],-1).unflatten(-1,(3,3))
            delta=(mean[...,None,:]+(chol@self.corners.T).transpose(-1,-2))*self.scale
            cov=mean,chol
        zero=delta[:,:,:1]*0
        return torch.cat((zero,delta),2),self.prior_logits(state),state,cov
    def posterior(self,state,sensor,prior_logits):
        return (prior_logits+self.measure(torch.cat([state,sensor],-1))).softmax(-1)

def weighted(z,w):
    """Mean translation and circular mean yaw for a posterior over SE(2)."""
    xy=(w[...,None]*z[...,:2]).sum(2)
    angle=z[...,2]
    a=torch.atan2((w*angle.sin()).sum(2),(w*angle.cos()).sum(2))
    return torch.cat((xy,a[...,None]),-1)

def world(offsets,h):
    dims=(1,)*(offsets.ndim-2)
    phi=h.reshape(len(h),*dims)
    return torch.cat((motion_model.rotate(offsets[...,:2],phi),offsets[...,2:]),-1)

def prior(p,d,r,h,net):
    """Returns 9 forecast poses, their priors, and state for later range updates."""
    source=p[:,:-1]
    if not source.size(1):
        q=source[:,:,None].expand(-1,-1,9,-1,-1)
        return q,p.new_empty(len(p),0,9),None
    base=baseline(source)
    x=motion_model.features(source,d[:,:-1],r[:,:-1],h)
    z,l,s,_=net.generate(x)
    return act(base[:,:,None],world(z,h)),l.softmax(-1),(base,z,l,s)

def posterior(p,d,r,h,net,state,sensor=None):
    """Returns weights and a predicted pose after assimilating the new packet."""
    if state is None:return p.new_empty(len(p),0,9),p[:,:0]
    base,z,l,s=state
    if sensor is None:sensor=innovation(p,d,r,h)
    w=net.posterior(s,sensor,l)
    return w,act(base,world(weighted(z,w),h))

def blend(p,pose,gain):
    """Transfer the predicted SE(2) correction onto current measured fleet shape."""
    c=p[:,1:].mean(2,True);v=pose.mean(2,True)
    a,b=p[:,1:]-c,pose-v
    angle=torch.atan2((a[...,0]*b[...,1]-a[...,1]*b[...,0]).sum(-1),(a*b).sum((-1,-2)))
    z=torch.cat([(v-c).squeeze(2),angle[...,None]],-1)
    return torch.cat([p[:,:1],act(p[:,1:],gain*z)],1)

def current_delta(p,d,r,h,net,scheme,gate):
    """Return a correction after assimilating current observations, [B,T,3]."""
    if p.size(1)==1:return p.new_zeros(len(p),1,3)
    _,_,state=prior(p,d,r,h,net)
    return delta_from_state(p,d,r,h,net,state,scheme,gate)

def delta_from_state(p,d,r,h,net,state,scheme,gate):
    w,est=posterior(p,d,r,h,net,state)
    if scheme=='offset':
        delta=world(weighted(state[1],w),h)
    elif scheme=='pose':
        c=p[:,1:].mean(2,True);v=est.mean(2,True)
        a,b=p[:,1:]-c,est-v
        angle=torch.atan2((a[...,0]*b[...,1]-a[...,1]*b[...,0]).sum(-1),(a*b).sum((-1,-2)))
        delta=torch.cat([(v-c).squeeze(2),angle[...,None]],-1)
    else:raise ValueError(scheme)
    if gate=='distance':
        spread=(d-d[:,:1]).square().mean(-1).sqrt().cummax(1).values[:,1:]
        # Frozen transition previously fitted on training direct-range changes.
        delta=delta*torch.sigmoid((spread-11.754579544)/2.938644886)[...,None]
    elif gate!='all':raise ValueError(gate)
    return F.pad(delta,(0,0,1,0))
