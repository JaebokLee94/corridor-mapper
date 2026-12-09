import torch

LAGS=(1,3,7,15,31)

RANKS=4

def inverse2(H):
    a,b=H[...,0,0],H[...,0,1]
    c,d=H[...,1,0],H[...,1,1]
    return torch.stack([d,-b,-c,a],-1).view_as(H)/(a*d-b*c).clamp_min(1.e-8)[...,None,None]

def seed(p,r):
    # Point hypotheses on rays from each scan centroid. A candidate direction
    # receives votes from every pair with a consistent upper ellipse support.
    n=p.shape[-2]
    i,j=torch.triu_indices(n,n,1,device=p.device)
    alpha=torch.linspace(-1.40,1.40,49,device=p.device)
    normal=torch.stack([alpha.sin(),alpha.cos()],-1)
    c=p.mean(-2,True)
    a,b=(p-c)[:,i],(p-c)[:,j]
    d=r[...,:RANKS]
    tangent=torch.stack([alpha.cos(),-alpha.sin()],-1)
    width=(d.square().unsqueeze(-1)-((a-b)@tangent.T).square().unsqueeze(-2))
    h=(.5*(a+b)@normal.T).unsqueeze(-2)+.5*width.clamp_min(0).sqrt()
    good=(d>(a-b).norm(dim=-1,keepdim=True))[...,None]
    number=good.sum(1).clamp_min(1)
    u=(good*h).sum(1)/number
    w=good/(1+((h-u[:,None])/.7).square())
    height=(w*h).sum(1)/w.sum(1).clamp_min(1e-5)
    cost=(good*torch.log1p(((h-height[:,None])/.7).square())).sum(1)/number
    angle=cost.argmin(-1)
    radial=height.gather(2,angle[...,None])
    q=c+normal[angle]*radial
    live=(good.sum(1)>=2)&(radial>0)
    return q,live.squeeze(-1)

def factor(p,r,q,sigma,soft=True):
    # Linearize the noisy sum of two lengths with respect to q. Each pair
    # can associate with any current echo. Cauchy weights also reject misses.
    n=p.shape[-2]
    i,j=torch.triu_indices(n,n,1,device=p.device)
    ray=q[...,None,:]-p.unsqueeze(-3)
    dist=ray.norm(dim=-1).clamp_min(1e-4)
    unit=ray/dist[...,None]
    J=unit[...,i,:]+unit[...,j,:]
    predicted=dist[...,i]+dist[...,j]
    error=predicted[...,None]-r.unsqueeze(-3)
    mask=r.unsqueeze(-3)>0
    cost=error.square().masked_fill(~mask,1.e6)
    if soft:
        weights=torch.softmax(-cost/(2*.55**2),dim=-1)*mask
        residual=(error*weights).sum(-1)
        scale=(cost*weights).sum(-1)
    else:
        scale,idx=cost.min(-1)
        residual=error.gather(-1,idx[...,None])[...,0]
    w=(1+scale/sigma**2).reciprocal()*mask.any(-1)
    wt=J.transpose(-1,-2)*w.unsqueeze(-2)
    return wt@J,wt@residual[...,None],w.mean(-1)

def landmarks(p,r,soft=True):
    q,live=seed(p,r)
    eye=torch.eye(2,device=p.device,dtype=p.dtype)
    for sigma in (1.8,.9,.65):
        H,g,_=factor(p,r,q,sigma,soft)
        step=(inverse2(H+.035*eye)@g).squeeze(-1)
        q=q-step/(1+step.square().sum(-1,True)/25).sqrt()
    H,g,mass=factor(p,r,q,.65,soft)
    return q,H,g,mass*live

def action(q,c):
    # Position perturbation at q under a rotation about c. Divide the
    # angular column by 10 m to condition translation and yaw similarly.
    x,y=((q-c)/10).unbind(-1)
    one=torch.ones_like(x)
    zero=torch.zeros_like(x)
    return torch.stack([one,zero,-y,zero,one,x],-1).unflatten(-1,(2,3))

def edges(p,r,soft=True,sigma=1.7):
    B,T,N,_=p.shape
    pp,rr=p.flatten(0,1),r.flatten(0,1)
    z=[landmarks(a,b,soft) for a,b in zip(pp.split(320),rr.split(320))]
    q,H,g,mass=[torch.cat(part) for part in zip(*z)]
    lags=torch.as_tensor(LAGS,device=p.device)
    t=torch.arange(T,device=p.device)[:,None]
    prev=(t-lags).clamp_min(0)
    valid=(t>=lags)
    lookup=(prev[None]+torch.arange(B,device=p.device)[:,None,None]*T).flatten(0,1)
    center=pp.mean(1,True)
    blocks=[]
    eye=torch.eye(2,device=p.device,dtype=p.dtype)
    for idx in torch.arange(B*T,device=p.device).split(512):
        old=lookup[idx]
        point=q[old]
        W,u,quality=factor(pp[idx,None],rr[idx,None],point,sigma,soft)
        # Marginalize each point's two unknown coordinates by Schur complement.
        # Both old and current scans contribute a measurement-only Jacobian.
        A=W@inverse2(H[old]+W+.001*eye)
        precision=A@H[old]
        precision=.5*(precision+precision.transpose(-2,-1))
        score=u-A@(g[old]+u)
        confidence=(quality*mass[old])*valid[idx%T,:,None]
        J=action(point,center[idx,None])
        oldJ=action(point,center[old])
        JT=J.transpose(-1,-2)*confidence[...,None,None]
        lhs=(JT@precision@J).sum(-3)
        rhs=(JT@score).sum(-3)
        back=(JT@precision@oldJ).sum(-3)
        blocks.append(torch.cat([lhs,back,rhs],-1))
    return torch.cat(blocks).view(B,T,len(LAGS),3,7),prev

def solve(factors,damping=.35,coupling=.5,yaw=1.):
    # A causal block substitution. Past corrections are already fixed.
    z,prev=factors
    L=z[...,:3].sum(2)
    ridge=z.new_tensor([1.,1.,yaw]).diag()*damping
    rhs=torch.cat([z[...,6:].sum(2),z[...,3:6].transpose(2,3).flatten(-2)],-1)
    v=torch.linalg.solve_ex(L+ridge,rhs)[0]
    d=v[...,0]
    if coupling:
        link=v[...,1:].unflatten(-1,(len(LAGS),3))
        state=torch.zeros_like(d)
        for t in range(1,len(prev)):
            offset=state[:,prev[t]].flatten(1)
            state[:,t]=d[:,t]+coupling*(link[:,t].flatten(-2)@offset[...,None]).squeeze(-1)
        d=state
    return d

def apply(p,d,gain=1.,rotate=1.):
    center=p.mean(2,True)
    x,y=(p-center).unbind(-1)
    angle=d[...,2:3]*(.1*gain*rotate)
    c,s=angle.cos(),angle.sin()
    out=center+gain*d[...,:2].unsqueeze(2)+torch.stack([c*x-s*y,s*x+c*y],-1)
    out[:,0]=p[:,0]
    return out

@torch.no_grad()
def correct(p,s,e,h):
    from .rigid_train import predict
    return predict(p,s,e,h,['rigidshort','rigidmed','rigidfull'])
