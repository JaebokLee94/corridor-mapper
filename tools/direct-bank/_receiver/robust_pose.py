"""Causal, evidence-gated rigid motion on float32 p[B,T,N,2] in world metres.
d[B,T,N(N-1)/2] and r[B,T,P,6] contain only observed ranges. h[B] in radians.
Limits cover joint changes in relative distances; pure rigid displacement is invisible to d.
"""
import torch
if __package__:
    from . import prop_guard, prop_update, proplink
else:
    import prop_guard, prop_update, proplink

def rigid_fraction(p, initial, weight):
    """Interpolate a proper rotation and the centroid translation, preserving all pair distances."""
    c=p.mean(2,keepdim=True)
    e=initial.mean(2,keepdim=True)
    a=p-c
    b=initial-e
    dot=(a*b).sum((-1,-2))
    cross=(a[...,0]*b[...,1]-a[...,1]*b[...,0]).sum(2)
    yaw=torch.atan2(cross,dot)
    candidate=c+weight[...,None,None]*(e-c)+proplink.rotate(a,(weight*yaw)[...,None])
    return torch.where(weight[...,None,None]>0,candidate,p)

def correct(p,first,d,r,h,delta,level,shrink):
    if shrink=='learned':
        if __package__:from . import robust_gain
        else:import robust_gain
        z=robust_gain.weights(p,d,r,h,delta)
        axes=proplink.rotate(delta[...,:2],-h[:,None])*z[...,:2]
        delta=torch.cat((proplink.rotate(axes,h[:,None]),delta[...,2:]*z[...,2:]),-1)
    else:
        delta=delta*float(shrink)
    source=rigid_fraction(p,first,level)
    moved=proplink.act(source,delta*level[...,None])
    return source,torch.where(level[...,None,None]>0,moved,p)

def apply(p,d,r,h,component_settings,settings):
    level=prop_guard.strength(d,settings)
    if p.size(1)==1 or not level.any():
        return p,p
    first=prop_guard.initialize(p,d,r,h)
    parts={key:prop_update.component(key,p,d,r,h) for key in component_settings}
    delta=prop_update.mix(parts,component_settings,h)
    return correct(p,first,d,r,h,delta,level,settings['shrink'])
