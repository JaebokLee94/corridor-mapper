"""Scale an update by the observed change of inter-vehicle distances.
Fit the scale of each summary on training range histories; never use a speed flag.
d[B,T,P] float32 metres. Smooth positive ramp, causal 3-scan average and running peak.
"""
from functools import lru_cache
import torch
def stats(d):
    from math import ceil
    idx=torch.arange(d.size(1),device=d.device)
    smooth=(d+d.index_select(1,(idx-1).clamp_min(0))+d.index_select(1,(idx-2).clamp_min(0)))/3
    start=d[:,:1]
    dist=(smooth-start).abs()
    rms=dist.square().mean(-1).sqrt()
    upper=dist.topk(max(1,ceil(.25*d.size(-1))),dim=-1).values.mean(-1)
    # Net change of pair distances due to differential progress can persist through stops.
    return torch.stack((rms,upper),-1).cummax(1).values

def strength(d,cfg):
    scales=d.new_tensor(cfg['scale'])
    z=stats(d)/scales
    key=cfg['summary']
    evidence=z[...,0] if key=='rms' else (z[...,1] if key=='upper' else z.amax(-1))
    t=((evidence-cfg['start'])/cfg['width']).clamp(0,1)
    return t.square()*(3-2*t)

@lru_cache(None)
def initial_model():
    if __package__:
        from .propinit import Orientation
        from . import DEVICE,load_weights
        state=load_weights('models/proposal-initial.pt')
    else:
        from propinit import Orientation
        from shared_runtime._receiver import DEVICE
        state=torch.load('propinit-direct.pt',map_location=DEVICE,weights_only=True)
    net=Orientation(25)
    net.load_state_dict(state)
    return net.to(DEVICE).eval()

def initialize(p,d,r,h):
    if __package__:from . import propinit_online
    else:import propinit_online
    cfg=dict(mode='direct',gain=1.,evidence='direct',scale=1.,transport='centre')
    return propinit_online.predict(p,d,r,h,initial_model(),cfg)

def apply(p,d,r,h,base_cfg,cfg,driver):
    initial=initialize(p,d,r,h) if cfg.get('initial') else p
    if p.size(1)==1:return initial,initial
    gate=strength(d,cfg)
    # Preserve the released estimator exactly when all observed changes are small.
    if not gate.any():return initial,initial
    parts={k:driver.component(k,p,d,r,h) for k in base_cfg}
    delta=driver.mix(parts,base_cfg,h)
    q=driver.proplink.act(initial,delta*gate[...,None])
    return initial,torch.where(gate[...,None,None]>0,q,initial)

def wall(p,q,r,warp,driver):
    # Form the reference map directly at p (no interpolation of the zero strain).
    if __package__:from . import wallx_pick,update
    else:from shared_runtime._receiver import wallx_pick,update
    out=[]
    for a,b,rr in zip(p.split(8),q.split(8),r.split(8)):
        def refine(pp,ee,w,sites):
            v=update.update_wall(pp,ee,w,sites)
            if not warp or torch.equal(a,b):return v
            v2=driver.transported(pp,b,v,sites)
            return torch.where((a!=b).any((1,2,3))[:,None,None],v+warp*(v2-v),v)
        out.append(wallx_pick.map(a,rr,refine_wall=refine))
    return torch.cat(out)
