from . import lag
from . import expert
from .select_dev import blend

def combine(left,right,w,method):
    # Convex hull in x, leave the anchor fixed. At zero the shape cannot
    # be separated from the frame centre without violating the V1 constraint.
    if method=='all':return left*(1-w)+right*w
    p=left.clone()
    d=(right[...,0]-left[...,0]).mean(2,True)
    if method=='travel':d=d-d[:,:1]
    p[:,1:,:,0]+=w*d[:,1:]
    return p

def estimate(v,s,e,h,name):
    key,*more=name.split('~')
    q=expert.global_pose(blend(v,s,key),s,v[3]) if not key.startswith('lag') else None
    if q is not None and not more:return q
    z=expert.global_pose(expert.priors(v)[1],s,v[3])
    which=more[0] if more else key
    right=lag.correct(z,s,e,h,which) if which.startswith('lag') else z
    if not more:return right
    return combine(q,right,float(more[1]),more[2])
