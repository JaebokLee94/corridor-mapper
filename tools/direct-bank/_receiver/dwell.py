"""Causal stationary-fleet registration from direct and reflected range sets.

p[B,T,N,2], d[B,T,P] and r[B,T,P,E] are in metres; h[B] is unused. A trained
GRU reads range changes and estimates whether each of the last K increments was
stationary. Only the current and past packets contribute. The resulting correction
is a rigid planar transform, preserving all within-snapshot distances. Work
O(B T P E² L) with L=4 lags and E<=6, chunk batches to bound intermediate memory.
"""
from functools import lru_cache
from pathlib import Path
import math
import torch
from torch import nn

LAGS=(1,3,6,12)
HISTORY=5
WIDTH=14*len(LAGS)+1


def lag(x,k):
    if not k:return x
    idx=(torch.arange(x.size(1),device=x.device)-k).clamp_min(0)
    return x.index_select(1,idx)


def association(a,b,mode):
    """Symmetric partial one-to-one matching across times within each labeled pair.
    A mutual nearest pair of lengths gives a candidate correspondence. The returns
    used to make the association are measured scalar ranges, not reflection-point labels.
    """
    if mode=='wrong':b=b.roll(1,dims=2)
    va,vb=(a>0),(b>0)
    both=va[...,None]&vb[...,None,:]
    diff=(a[...,None]-b[...,None,:]).abs()
    if mode in ('matched','wrong'):
        masked=diff.masked_fill(~both,1e6)
        ai,bi=masked.argmin(-2),masked.argmin(-1)
        rank=torch.arange(a.size(-1),device=a.device)
        keep=(bi[...,None]==rank)&(ai[...,None,:]==rank[:,None])&both
    elif mode=='marginal':
        keep=both
    elif mode=='cyclic':
        # Deterministically break identity among same-pair candidate returns when more than one exists.
        card=vb.sum(-1,keepdim=True).clamp_min(1)
        rank=torch.arange(a.size(-1),device=a.device)
        partner=(rank+1)%card
        keep=both&(partner[...,None]==rank)
    else:raise ValueError(mode)
    count=keep.sum((-1,-2))
    denom=count.sum(2,True).clamp_min(1)
    capped=diff.clamp_max(8)
    measures=[(capped*keep).sum((-1,-2)).sum(2,True)/denom,
              ((capped.square()*keep).sum((-1,-2)).sum(2,True)/denom).sqrt(),
              ((diff<.65)&keep).sum((-1,-2)).sum(2,True)/denom,
              ((diff>1.35)&keep).sum((-1,-2)).sum(2,True)/denom,
              (count>0).float().mean(2,True),
              va.float().sum(-1).mean(2,True),
              (va.sum(-1)-vb.sum(-1)).abs().float().mean(2,True)]
    return torch.cat(measures,-1)


def features(d,r,mode):
    rolling=(d+lag(d,1)+lag(d,2))/3
    results=[]
    for k in LAGS:
        dr=(d-lag(d,k)).abs().clamp_max(10)
        smooth=(rolling-lag(rolling,k)).abs().clamp_max(10)
        direct=torch.cat([dr.mean(2,True),dr.square().mean(2,True).sqrt(),dr.amax(2,True),
                          (dr<.65).float().mean(2,True),smooth.mean(2,True),
                          smooth.square().mean(2,True).sqrt(),smooth.amax(2,True)],-1)
        if mode=='direct':echo=torch.zeros_like(direct)
        else:echo=association(r,lag(r,k),mode)
        results+= [direct,echo]
    results.append(d.new_full((*d.shape[:2],1),math.log1p(d.size(2))/4))
    return torch.asinh(torch.cat(results,-1))


class Dwell(nn.Module):
    def __init__(self):
        super().__init__()
        self.cell=nn.GRU(WIDTH,32,batch_first=True)
        self.readout=nn.Linear(32,HISTORY)

    def forward(self,x):
        return self.readout(self.cell(x)[0])


@lru_cache(None)
def model(mode,device):
    key='dwell-'+mode+'.pt'
    if __package__:
        from . import load_weights
        state=load_weights('models/'+key)
    else:state=torch.load(Path(__file__).with_name(key),map_location='cpu',weights_only=True)
    m=Dwell()
    m.load_state_dict(state)
    return m.to(device).eval()


def increments(p):
    centre=p.mean(2);q=p-centre[:,:,None,:];old=lag(q,1)
    angle=torch.atan2((old[...,0]*q[...,1]-old[...,1]*q[...,0]).sum(2),(old*q).sum((-1,-2)))
    return torch.cat([centre-lag(centre,1),angle[...,None]],-1)


def integrate(step,probs,cfg):
    """After K packets, freeze an edge's stationarity posterior. Optionally release accumulated drift as motion resumes."""
    z=((probs-cfg['threshold'])/(1-cfg['threshold'])).clamp(0,1)
    k=z.size(2)-1
    fixed=z[...,k:k+1]*lag(step,k)
    memory=cfg['memory']
    if memory:
        decay=torch.exp(-(1-z[...,0])/memory)
        values=[torch.zeros_like(fixed[:,0])]
        for t in range(1,len(decay[0])):
            values.append(values[-1]*decay[:,t,None]+fixed[:,t])
        total=torch.stack(values,1)
    else:total=fixed.cumsum(1)
    for age in range(k):total=total+z[...,age:age+1]*lag(step,age)
    release=cfg.get('release',0.)
    if release:
        # Return to the range-constrained estimate when the current and recent
        # packets consistently disagree with a stationary formation.
        active=(probs[...,0]/release).clamp_max(1)
        total=total*active[...,None]
    return -total


def corrected(p,offset,gain,yaw_gain):
    c=p.mean(2,keepdim=True)
    a=(offset[...,2]*yaw_gain).clamp(-1.5,1.5)
    q=p-c
    x=q[...,0]*(a.cos()-1)[...,None]-q[...,1]*a.sin()[...,None]
    y=q[...,0]*a.sin()[...,None]+q[...,1]*(a.cos()-1)[...,None]
    return p+offset[...,:2].unsqueeze(2)*gain+torch.stack([x,y],-1)


def apply(p,d,r,h,settings):
    if p.size(1)<=1 or not settings:return p
    mode=settings.get('feature_mode',settings['mode'])
    prob=model(settings['mode'],str(p.device))(features(d,r,mode)).sigmoid()
    offset=integrate(increments(p),prob,settings)
    return corrected(p,offset,settings['gain'],settings['yaw_gain'])
