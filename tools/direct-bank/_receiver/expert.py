from functools import lru_cache
import torch
from . import beam
from . import travel
from . import motion
from .adaptive import adaptive
from .contact import base
from .keys import gather
from .beam import before

@lru_cache(None)
def models():
    return motion.ensemble('beam-full'),{k:travel.restore(k) for k in ['fine','hop','dense']}

def measurements(s,e):
    # Rank-free symmetric nearest distances and a direct-range stationarity
    # score. A path birth may be informative even without a matching rank.
    r,d=s['r'],s['d']
    cols=[]
    for k in (1,2,4,8,16):
        prev=before(r,k)
        delta=(r[...,None]-prev.unsqueeze(-2)).abs()
        good=(r[...,None]>0)&(prev.unsqueeze(-2)>0)
        z=delta.masked_fill(~good,1000)
        near=torch.cat((z.amin(-1),z.amin(-2)),-1)
        ok=torch.cat((r>0,prev>0),-1)
        m=ok.sum((2,3)).clamp_min(1)
        dist=(d-before(d,k)).abs()
        dc=(e['count']-before(e['count'],k)).abs()
        cols.extend([dist.mean(-1),dist.square().mean(-1).sqrt(),(dist>.8).float().mean(-1),
            (dc>0).float().mean(-1),dc.mean(-1),dist.amax(-1)])
        for scale in (.4,1.,2.,5.):
            cols.append(((near<=scale)&ok).sum((2,3))/m)
        uniform=torch.exp(-.5*(dist/.57).square())
        cols.append(uniform.mean(-1))
    return torch.stack(cols,-1)

@torch.no_grad()
def encode(s,e,h,n,net,bg=None):
    branch,aux=net
    b,g=bg if bg is not None else (base(s,e,h,n)[0],adaptive(s,e,h,n))
    x,var,ref=motion.candidates(s,e,h,g,branch)
    f,u,v=[travel.estimate(aux[k],s,e,h,n) for k in ('fine','hop','dense')]
    direction=torch.stack([torch.where(h.cos()<0,-1.,1.),torch.ones_like(h)],1)
    z=(torch.stack([b,g,x,f,u,v],-2)-s['anchor'][:,None,None,None])*direction[:,None,None,None]
    c=z.mean(2)
    rel=z-c.unsqueeze(2)
    # Absolute translation and true travel length do not enter the features.
    i,j=torch.triu_indices(n,n,1,device=h.device)
    stress=(rel[:,:,i]-rel[:,:,j]).norm(dim=-1)-s['d'].unsqueeze(-1)
    obs=measurements(s,e)
    relative=rel-rel.mean(-2,True)
    center=c-c.median(2,True).values
    features=[beam.features(g,s,e,h),obs,center.flatten(2)/4,relative.square().mean(2).sqrt().flatten(2),
        stress.square().mean(2).sqrt(),rel[:,:,0].flatten(2)/8,var.sqrt().unsqueeze(-1)/4]
    for k in (1,4,12):
        change=(c-before(c,k))/(k**.5)
        features.extend([change.flatten(2), (change-change.mean(-2,True)).flatten(2)])
    fast=torch.cat(features,-1).clamp(-8,8)
    exact=(s['d']==before(s['d'],1)).all(2)&(s['r']==before(s['r'],1)).all((2,3))
    exact&=(e['count']==before(e['count'],1)).all(2)&(e['max']==before(e['max'],1)).all(2)
    assert torch.isfinite(fast).all() and torch.isfinite(z).all()
    return fast,z,ref,direction,exact

def resume(p,mask):
    k=torch.arange(mask.shape[1],device=mask.device)[None].expand_as(mask)
    return gather(p,torch.where(mask,0,k).cummax(1).values)

def priors(values):
    # Reuse exactly the two frozen readouts from the preceding trial.
    feat,z,ref,direct,dup=values
    b,g,x,f,_,_=z.unbind(3)
    c=torch.stack([q[...,0].mean(2) for q in [x,b,f]],2)
    xc,bc,fc=c.unbind(2)
    med=c.median(2).values
    var=(feat[...,129+55+12+12+6+12]*4).square()
    initial=xc+.45*(fc-xc)/(1+(fc-xc).square()/(var+2.25))
    lower=torch.minimum((xc-bc).abs(),(xc-fc).abs())
    outside=(xc-bc)*(xc-fc)>0
    support=(lower/(3+(bc-fc).abs()+var.sqrt())).square()*outside
    shift=initial+support/(1+support)*(med-initial)
    def project(p,center,reset):
        q=p.clone();q[...,0]+=(center-q[...,0].mean(-1))[...,None]
        if reset:q[:,0]=p[:,0]
        q[:,0,0]=0
        return gather(q,ref)
    return project((x+f)*.5,initial,False),project((2*g+b+f)*.25,shift,True)

def global_pose(p,s,sign):
    return p*sign[:,None,None]+s['anchor'][:,None,None]
