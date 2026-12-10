"""Frozen fusion of measurement-derived formation proposals and optional map transport."""
from functools import lru_cache
import torch
from torch.nn import functional as F
if __package__:
    from . import proplink
    from . import DEVICE,LOCK,load_weights
else:
    import proplink
    from shared_runtime._receiver import DEVICE

def make(kind,ck):
    if kind=='bank':
        if __package__:from . import propbank as m
        else:import propbank as m
        net=m.ProposalNet('wta')
    elif kind=='filter':
        if __package__:from . import propfilter as m
        else:import propfilter as m
        net=m.ProposalFilter(ck['dim'],ck['config']['mode'])
    elif kind=='link':
        cfg=ck['cfg']
        net=proplink.LinkNet(cfg['lk'],cfg['ctx'],cfg['mode'])
    elif kind=='turn':
        if __package__:from . import propturn as m
        else:import propturn as m
        net=m.Turn(ck['dim'])
    else:raise ValueError(kind)
    net.load_state_dict(ck['model'] if kind=='filter' else ck['state'])
    return net.to(DEVICE).eval()

@lru_cache(None)
def model(kind):
    if __package__:ck=load_weights(f'models/proposal-{kind}.pt')
    else:
        names={'bank':'propbank_wta.pt','filter':'propfilter-mixture.pt','link':'proplink-links.pt','turn':'propturn.pt'}
        ck=torch.load(names[kind],map_location=DEVICE,weights_only=True)
    return make(kind,ck)

def component(kind,p,d,r,h):
    net=model(kind)
    if kind=='bank':
        if __package__:from . import propbank
        else:import propbank
        return propbank.current_delta(p,d,r,h,net,'offset','distance')*.4
    if kind=='filter':
        if __package__:from . import propfilter
        else:import propfilter
        return net(propfilter.features(p,d,r,h),h)*.5
    if kind=='link':
        return net(*proplink.encode(p,d,r,h),h)*.25
    if __package__:from . import propturn
    else:import propturn
    return net(propturn.features(p,d,r,h),h)

def mix(parts,cfg,h):
    # Gains apply along V1's initial axes; no assumed global direction or speed.
    vectors=[]
    for kind,weights in cfg.items():
        z=parts[kind]; v=proplink.rotate(z[...,:2],-h[:,None])
        vectors.append(torch.cat((v,z[...,2:]),-1)*z.new_tensor(weights))
    delta=torch.stack(vectors).sum(0)
    return torch.cat([proplink.rotate(delta[...,:2],h[:,None]),delta[...,2:]],-1)

def updated(p,d,r,h,cfg):
    if p.shape[1]==1:return p
    return proplink.act(p,mix({k:component(k,p,d,r,h) for k in cfg},cfg,h))

def transported(p,q,w,proposals):
    """Move each wall location by the frame-dependent SE(2) of the contacts that support it.
    Scatter sparse weights to a 0.5 m map and smooth across 13 neighbouring columns;
    work O(observed contacts + 13*501) per scene. p/q[B,T,N,2], w[B,501,2].
    """
    xy,weight=proposals
    ids=(weight>1e-5).nonzero(as_tuple=True)
    ix,t=ids[:2]
    point=xy[ids]; mass=weight[ids]
    c=p.mean(2); e=q.mean(2)
    a=p-c[:,:,None]; b=q-e[:,:,None]
    yaw=torch.atan2((a[...,0]*b[...,1]-a[...,1]*b[...,0]).sum(2),(a*b).sum((-1,-2)))
    shift=e[ix,t]+proplink.rotate(point-c[ix,t],yaw[ix,t])-point
    origin=(p[...,0].amin((1,2))+p[...,0].amax((1,2)))*.5-125
    where=(point[:,0]-origin[ix])*2
    cols=where.round().long().clamp(0,500)
    z=w.new_zeros(len(p)*501,3)
    z.index_add_(0,ix*501+cols,torch.cat((shift,torch.ones_like(mass[:,None])),1)*mass[:,None])
    z=z.view(len(p),501,3).transpose(1,2)
    kernel=(-.5*(torch.arange(-6,7,device=p.device)/2.5).square()).exp()
    value=F.conv1d(z,kernel.expand(3,1,-1).contiguous(),padding=6,groups=3).transpose(1,2)
    return w+value[...,:2]/(value[...,2:]+.1)

def scene_map(p,q,r,wall_cfg):
    if __package__:from . import wallx_pick,update
    else:from shared_runtime._receiver import wallx_pick,update
    fraction,warp=wall_cfg
    if fraction==1:return wallx_pick.map(q,r,refine_wall=update.update_wall)
    # Preserve rigid formation geometry at intermediate poses.
    c=p.mean(2); e=q.mean(2); a=p-c[:,:,None];b=q-e[:,:,None]
    da=torch.atan2((a[...,0]*b[...,1]-a[...,1]*b[...,0]).sum(2),(a*b).sum((-1,-2)))
    source=proplink.act(p,torch.cat([e-c,da[...,None]],-1)*fraction)
    result=[]
    for x,y,rr in zip(source.split(8),q.split(8),r.split(8)):
        def refine(pp,ee,w,sites):
            v=update.update_wall(pp,ee,w,sites)
            return v+warp*(transported(pp,y,v,sites)-v) if warp else v
        result.append(wallx_pick.map(x,rr,refine_wall=refine))
    return torch.cat(result)
