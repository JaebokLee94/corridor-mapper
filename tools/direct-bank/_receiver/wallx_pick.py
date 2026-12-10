import torch
from . import wallx
from . import pick
from .extension import spline

def sparse(xy,w):
    keys=(w>0).nonzero(as_tuple=True)
    return torch.stack(keys,1),torch.cat([xy[keys],w[keys][:,None]],1)

def refine(p,x,y,v,items,mode='mass'):
    """Local first-order contact fit with Cauchy rejection of disagreeing modes.
    Seven neighbours per nonzero proposal. O(7Q) work and memory for Q proposals.
    """
    n=p.shape[2]
    i,j=torch.triu_indices(n,n,1,device=p.device)
    indices,values=items
    scene,t,pair,rank,site=indices.long().unbind(1)
    xy,w=values[:,:2],values[:,2]
    # The ellipse gradient is the sum of the two incident unit vectors.
    unit=torch.nn.functional.normalize
    g=unit(xy-p[scene,t,i[pair]],dim=1)+unit(xy-p[scene,t,j[pair]],dim=1)
    slope=(-g[:,0]/g[:,1].clamp_min(.05)).clamp(-3,3)
    u=(xy[:,0]-x[scene,0])*2
    cols=(u.round().long()[:,None]+torch.arange(-3,4,device=p.device)).clamp(0,500)
    dx=.5*(cols-u[:,None])
    delta=xy[:,1:]+slope[:,None]*dx-y[scene[:,None],cols]
    if mode=='top':w=w*(site==0)
    if mode=='sharp':w=w.square()
    if mode=='multi':w=w*(rank>0)
    if mode=='first':w=w*(rank==0)
    scale=(.7 if mode=='narrow' else 1.4)*(1+.6*slope.square()).sqrt()
    # Fit the intercept with slope fixed to the tangent of each candidate.
    weights=w[:,None]*torch.exp(-.5*(dx/.69).square())/(1+(delta/scale[:,None]).square())
    key=(scene[:,None]*501+cols).flatten()
    def pool(a):return torch.zeros_like(y).flatten().scatter_add_(0,key,a.flatten()).view_as(y)
    return spline(pool(delta*weights)/(pool(weights)+(.9 if n==3 else 6.)),v)

@torch.no_grad()
def map(p,r,record=None,*,refine_wall=None):
    out=[]
    for a,e in zip(p.split(12),r.split(12)):
        x,b,v,z=tuple(torch.cat(t,0) for t in zip(*wallx.blocks(a,e)))
        raw=wallx.basewall(z,b,v)
        y=raw+spline(wallx.correction(wallx.readout(),z,raw-b),v)
        xy,weight=pick.propose(a,e)
        if record is not None:
            record.append(xy[...,0,:].masked_fill((weight[...,0]<=0)[...,None],torch.nan).cpu())
        delta=refine(a,x,y,v,sparse(xy,weight),mode='narrow')
        wall=torch.stack([x,y+.5*delta],-1).masked_fill(~v[...,None],torch.nan)
        # Both fits use the same five hypotheses and masses for each echo.
        if refine_wall is not None:
            wall=refine_wall(a,e,wall,(xy,weight))
        out.append(wall)
    return torch.cat(out)
