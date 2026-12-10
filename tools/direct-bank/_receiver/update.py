"""Refine a Direct Predict prefix from measured ranges only.
Pose [B,T,N,2] in metres, echoes [B,T,P,6], direct [B,T,P],
V1 heading [B] in radians. Blend common translations and yaw about the
same centre to keep the measured inter-vehicle geometry of each formation.
"""
from functools import lru_cache
import torch
from . import LOCK,DEVICE,load_weights
from . import motion_model
from .evidence_gain import gain as evidence_gain

CONFIG=LOCK['direct_update']
@lru_cache(None)
def model(kind):
    if kind=='motion':
        net=motion_model.MotionModel(CONFIG['motion_width'],CONFIG['motion_mode'])
    elif kind=='association':
        from .assoc_model import Correction
        net=Correction()
    elif kind=='wall':
        from .posterior_wall import Height
        net=Height()
    else:
        raise ValueError('Unrecognized receiver component')
    net.load_state_dict(load_weights('models/update-'+kind+'.pt'))
    return net.to(DEVICE).eval()

def adjust(p,r,d,h):
    blend=CONFIG['blend']
    if p.size(1)==1 or CONFIG['pose']=='base':
        return p
    delta=0
    if blend<1:
        x=motion_model.features(p,d,r,h)
        delta=(1-blend)*CONFIG['motion_gain']*model('motion')(x,h)
    if blend>0:
        from . import assoc_model
        name=CONFIG['pose']
        if name=='context':
            f=p.new_zeros(*p.shape[:2],9,12)
            proposal=model('association')(assoc_model.inputs(p,d,f),name)
        else:
            proposal=assoc_model.correction(p,d,r,model('association'),name)
        delta=delta+blend*CONFIG['assoc_gain']*proposal
    return motion_model.act(p,evidence_gain(d,CONFIG['gate'])*delta)

def update_wall(p,r,wall,proposals=None):
    if CONFIG['wall_gain']==0:
        return wall
    from . import posterior_wall
    return posterior_wall.apply(p,r,wall,model('wall'),CONFIG['wall_gain'],proposals)
