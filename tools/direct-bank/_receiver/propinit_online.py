"""Early proper rotation/correction, faded by initial-versus-current range evidence.
No time index or new sensor; continuous SE(2) corrections preserve all pair distances.
A reflected configuration cannot be continuously faded to a proper one while preserving
all distances, so this diagnostic always uses the proper branch.
"""
import torch
if __package__:
    from .propinit import t0_inputs, choose, rotate
else:
    from propinit import t0_inputs, choose, rotate

def evidence(d,r,kind):
    dd=(d-d[:,:1]).abs()
    if kind=='direct': return dd.median(2).values.cummax(1).values
    # Symmetric closest-echo change across the current and first unordered echo packets.
    a,b=r[:,:1,...,:,None],r[...,None,:]
    av,bv=a>0,b>0
    common=av.any(-2).squeeze(-1)&bv.any(-1).squeeze(-1)
    diff=(a-b).abs().masked_fill(~(av&bv),1e6)
    fwd=diff.amin(-1).masked_fill(~av.squeeze(-1),0).sum(-1)/av.squeeze(-1).sum(-1).clamp_min(1)
    back=diff.amin(-2).masked_fill(~bv.squeeze(-2),0).sum(-1)/bv.squeeze(-2).sum(-1).clamp_min(1)
    re=(fwd+back)*.5
    # Missing echoes leave the pair's directly observed distance change as fallback.
    packet=torch.where(common,(dd+re)*.5,dd)
    return packet.median(2).values.cummax(1).values

def transition(p,h,angle,z,scale,kind):
    weight=1/(1+(z/scale).square())
    theta=angle[:,None]*weight
    anchor=p[:,:,:1];centre=p.mean(2,True)
    first=anchor[:,:1]+rotate(p[:,:1]-anchor[:,:1],angle[:,None,None])
    if kind=='anchor':
        out=anchor+rotate(p-anchor,theta[:,:,None])
    elif kind=='centre':
        offset=(first.mean(2,True)-centre[:,:1])*weight[:,:,None,None]
        out=centre+offset+rotate(p-centre,theta[:,:,None])
    else:raise ValueError(kind)
    return torch.cat([first,out[:,1:]],1)

def predict(p,d,r,h,model,config):
    xx,prior=t0_inputs(p,d,r,h)
    angle,_=choose(prior+config['gain']*model(xx,torch.ones_like(xx[...,0],dtype=torch.bool),prior,config['mode']),False)
    z=evidence(d,r,config['evidence'])
    return transition(p,h,angle,z,config['scale'],config['transport'])

