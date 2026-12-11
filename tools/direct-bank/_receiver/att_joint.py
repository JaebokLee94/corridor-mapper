"""Corrections to a frozen range-only Direct receiver. Positions are metres [B,T,N,2].
Every pose correction is a rotation about the measured formation centre plus a
world translation. Walls are returned only at the end of the observed prefix.
"""
import torch
if __package__:
    from . import proplink,prop_guard,prop_update
else:
    from robust_runtime._receiver import proplink,prop_guard,prop_update

def rigid_delta(p,q):
    """Least-squares proper alignment of the same vehicle IDs, with no truth."""
    a=p-p.mean(2,True); b=q-q.mean(2,True)
    dot=(a*b).sum((-2,-1))
    cross=(a[...,0]*b[...,1]-a[...,1]*b[...,0]).sum(-1)
    ang=torch.atan2(cross,dot)
    return torch.cat([(q-p).mean(2),ang[...,None]],-1)

def component(p,d,r,h,cfg):
    head=cfg['head']
    if head=='plane':
        if __package__:from . import attpose as model
        else:import attpose as model
    elif head=='flow':
        if __package__:from . import attpose_flow as model
        else:import attpose_flow as model
    elif head=='repeat':
        if __package__:from . import attrepeat as model
        else:import attrepeat as model
    else:raise ValueError(head)
    if p.size(1)==1:return p
    return model.apply(p,d,r,h,cfg)

def pose(p,d,r,h,settings):
    items=settings['components']
    if not items or p.size(1)==1:return p
    z=sum(it['weight']*rigid_delta(p,component(p,d,r,h,it)) for it in items)
    # Keep V1 and the initially inferred shape exactly as in the released model.
    q=torch.where(z.abs().amax(-1)[...,None,None]>0,proplink.act(p,z),p)
    return torch.cat([p[:,:1],q[:,1:]],1)

def mapped(source,p,q,r,warp,settings):
    mode=settings['transport']
    if mode=='original':return prop_guard.wall(source,p,r,warp,prop_update)
    if mode=='transport':return prop_guard.wall(source,q,r,warp,prop_update)
    if mode=='rebuild':return prop_guard.wall(q,q,r,warp,prop_update)
    raise ValueError(mode)

def postwall(q,r,w,cfg):
    if not cfg or cfg.get('mode')=='baseline' or not cfg.get('gain'):return w
    if __package__:from . import attwall
    else:import attwall
    return attwall.apply(q,r,w,cfg)
