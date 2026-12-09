import torch
from torch.nn import functional as F
from .joint import history, surface

def grid(p,r,ids):
    # One sample every 75 cm. Coordinates are relative to the ellipse center.
    i,j=torch.triu_indices(p.shape[2],p.shape[2],1,device=p.device)
    a,r0=history(p,r,ids,10)
    q,obs=a[:,-1],r.flatten(0,1)[ids]
    t,link,k=(obs>0).nonzero(as_tuple=True)
    u=q[t,i[link]];v=q[t,j[link]]
    dx,dy=(u-v).split(1,1)
    cx,cy=((u+v)/2).split(1,1)
    y=obs[t,link]
    d=y.gather(1,k[:,None]); rank=k[:,None]
    minor=(d.square()-dx.square()-dy.square())/4
    xx=(minor+.25*dx.square()).clamp_min(.0001)
    z=torch.arange(-48,49,device=q.device)[None]*.75
    x=cx+z
    f=1-z.square()/xx
    support=(f>0)&(minor>0)
    h=.5*d*(minor.clamp_min(0)/xx).sqrt()
    height=cy+.25*dx*dy/xx*z+h*f.clamp_min(0).sqrt()
    delta=.25*dx*dy/xx-z*h/xx/f.clamp_min(.001).sqrt()
    center=q.mean(1)
    fields=[z.abs()/20,z.abs()/xx.sqrt(),(height-cy)/30,delta.abs(),support.float(),
            d/55, rank.float()/3,(y>0).sum(1,True)/4,(d-y[:,:1])/20,
            dx.abs()/8,dy.abs()/8,(x-center[t,0,None]).abs()/20]
    for length in [1,10]:
        gx,gy,gm=surface(a[:,-length:],r0[:,-length:],i,j)
        # Interpolate only across two supported cells, never across a gap.
        pos=(x-gx[t,:1])/1.25
        left=pos.floor().long().clamp(0,gx.shape[1]-2)
        off=pos-left
        good=(off>=0)&(off<=1)&gm[t[:,None],left]&gm[t[:,None],left+1]
        first=gy[t[:,None],left]; second=gy[t[:,None],left+1]
        gap=first+(second-first)*off-height
        slope=(second-first)/1.25
        fields.extend([good.float(),gap.masked_fill(~good,0)/4,(slope-delta).abs().masked_fill(~good,0),
                       slope.abs().masked_fill(~good,0)])
    features=torch.stack(torch.broadcast_tensors(*fields),1).clamp(-5,5)
    return (t,link,k),x,height,support,features

def choose(score,x,y,ok):
    # Greedy nonmaximum suppression. Integrate around each hypothesis before
    # suppressing the posterior mass it already covers, at most five outputs.
    w=score.masked_fill(~ok,-1e7).softmax(1)*ok
    ids=torch.arange(x.shape[1],device=x.device)
    points=[]; mass=[]
    for _ in range(5):
        density=F.avg_pool1d(w[:,None],7,1,3)[:,0]*7
        k=density.masked_fill(~ok,-1).argmax(1,True)
        kernel=(ids[None]-k).abs()<=3
        weights=w*kernel
        m=weights.sum(1)
        # Use an actual ellipse sample even for broad/flat posteriors.
        points.append(torch.cat([v.gather(1,k) for v in [x,y]],1))
        mass.append(m)
        w=w.masked_fill(kernel,0)
    return torch.stack(points,1),torch.stack(mass,1)
