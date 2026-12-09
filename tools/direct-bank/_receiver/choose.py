import torch
from .expert import resume
from .beam import before
from . import rigid
from . import tangentnet
from . import fusion
from . import net

def extract(p,q):
    a=p-p.mean(2,True);b=q-q.mean(2,True)
    rot=torch.atan2((a[...,0]*b[...,1]-a[...,1]*b[...,0]).sum(-1),(a*b).sum((2,3)))
    return torch.cat([(q-p).mean(2),rot[...,None]],-1)

def components(p,s,e,h,names):
    out={}
    if 'R' in names:out['R']=extract(p,rigid.correct(p,s,e,h))
    if 'T' in names:out['T']=extract(p,tangentnet.correct(p,s,e,h,'tangent+tangentU',gain=1.))
    for key,models in [('J',('sejoint','sesmall')),('L',('selocal',)),('S',('sesensor',))]:
        if key in names:out[key]=extract(p,fusion.correct(p,s,e,h,models))
    return out

def shape(p,s,lamb):
    if not lamb:return p
    c=p.mean(2,True)
    return c+net.stress_refine(p-c,s['d'],lamb,4)

def combine(p,q,s,e,parts,weights):
    # Interpolate rotations on the local branch of SO(2), not raw vehicle xy.
    delta=sum(parts[k]*p.new_tensor(w) for k,w in weights.items())
    ctr=p.mean(2,True)
    a=delta[...,2:3]
    x,y=(q-q.mean(2,True)).unbind(-1)
    z=ctr+delta[...,:2].unsqueeze(2)+torch.stack([x*a.cos()-y*a.sin(),x*a.sin()+y*a.cos()],-1)
    z[:,0]=p[:,0]
    same=(s['d']==before(s['d'],1)).all(2)&(s['r']==before(s['r'],1)).all((2,3))
    same&=(e['count']==before(e['count'],1)).all(2)&(e['max']==before(e['max'],1)).all(2)
    return resume(z,same)

@torch.no_grad()
def estimate(p,s,e,h,choice):
    from . import launch_pose
    weights,lamb,gain=choice
    z=combine(p,shape(p,s,lamb),s,e,components(p,s,e,h,weights),weights)
    z[:,0]=p[:,0]+gain*launch_pose.correct(p,s,h)
    same=(s['d']==before(s['d'],1)).all(2)&(s['r']==before(s['r'],1)).all((2,3))
    same&=(e['count']==before(e['count'],1)).all(2)&(e['max']==before(e['max'],1)).all(2)
    return resume(z,same)
