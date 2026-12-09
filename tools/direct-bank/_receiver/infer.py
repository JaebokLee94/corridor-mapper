from . import load_weights, DEVICE
import torch
from .graph import Graph, initial_frame
from .net import stress_refine

def model_output(name,inputs,bearing):
    checkpoint=load_weights('models/'+name+'.pt')
    assert checkpoint['config']['heading']==(bearing is not None)
    model=Graph().to(DEVICE)
    model.load_state_dict(checkpoint['weights'])
    model.eval()
    x,g=inputs
    if bearing is None:
        bearing=x.new_zeros(len(x),2)
    q,c,_,_,logit=model(x,g,bearing)
    return q+c.unsqueeze(2),logit

def refine(p,obs,weight):
    # The direct-distance residual is invariant to reflection. Solve it once.
    m=p.mean(2,True)
    p=m+stress_refine(p-m,obs['d'],weight)
    p[:,0]=p[:,0]-p[:,0,:1].clone()
    return p

def to_world(p,side,anchor):
    # A single global coordinate transformation, not a constraint on increments.
    x=p[...,0]*side[:,:,None]
    return torch.stack([x,p[...,1]],-1)+anchor[:,None,None]

def predict(local,obs,arm,theta,weight):
    p,logit=local
    p=refine(p,obs,weight)
    side=torch.where(logit.squeeze(-1)>=0,1.,-1.)
    if arm!='blind':
        _,known=initial_frame(theta)
        side=torch.where(known[:,None]!=0,known[:,None],side)
    # Retain both mirror maps until the current observation. At T=100 classify
    # the entire final wall once. Never retroactively replace reported poses.
    poses=to_world(p,side,obs['anchor'])
    foci=to_world(p,side[:,-1:],obs['anchor'])
    assert torch.equal(poses[:,0,0],obs['anchor']) and torch.isfinite(poses).all()
    return poses,foci

def ensemble(states,names):
    return tuple(torch.stack(tensors).mean(0) for tensors in zip(*(states[k] for k in names)))
