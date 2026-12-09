from functools import lru_cache
from . import load_weights, DEVICE
import torch
from . import beam

@lru_cache(None)
def ensemble(name):
    result=[]
    for state in load_weights('models/'+name+'.pt'):
        m=beam.Filter().to(DEVICE);m.load_state_dict(state);result.append(m.eval())
    return result

def candidates(s,e,h,g,models):
    inputs=beam.features(g,s,e,h)
    outputs=[m(inputs) for m in models]
    mean=lambda a:torch.stack(a).mean(0)
    dx=mean([z[0] for z in outputs])
    prob=mean([z[1].softmax(-1) for z in outputs])
    var=(prob*models[0].bins.square()).sum(-1)-(prob*models[0].bins).sum(-1).square()
    side=torch.where(h.cos()<0,-1.,1.)
    x=g.clone();x[...,0]+=side[:,None,None]*dx[...,None]
    hold=mean([z[2].sigmoid() for z in outputs])
    dupe=(s['d']==beam.before(s['d'],1)).all(-1)&(s['r']==beam.before(s['r'],1)).all((-1,-2))
    dupe&=(e['count']==beam.before(e['count'],1)).all(-1)&(e['max']==beam.before(e['max'],1)).all(-1)
    k=torch.arange(g.shape[1],device=g.device)[None].expand_as(hold)
    ref=torch.where((hold>.5)|dupe,0,k).cummax(1).values
    return x,var.clamp_min(0),ref
