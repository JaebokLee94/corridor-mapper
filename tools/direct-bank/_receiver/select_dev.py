from . import router
from . import expert
from functools import lru_cache

get=lru_cache(None)(router.restore)

def blend(v,s,name):
    old,prior=expert.priors(v)
    if name=='Trial':return old
    if name=='Hybrid3':return prior
    if name=='B':return v[1][...,0,:]
    members,mask,policy=name.split('_')
    group=[get(t) for t in members.split('+')]
    q=router.infer(v,group,.4 if policy=='ls' else None,s,mask)
    if policy=='blend':return .25*prior+.75*q
    if policy=='xonly':
        r=prior.clone()
        r[...,0]+=(q[...,0]-prior[...,0]).mean(2,True)
        r[:,0]=prior[:,0]
        return r
    if policy=='displacement':
        r=q.clone()
        # Replace only the horizontal displacement with the mixed estimate.
        r[...,0]+=.35*((prior[...,0]-prior[:,:1,:,0])-(q[...,0]-q[:,:1,:,0])).mean(2,True)
        return r
    assert policy in ('ls','raw')
    return q
