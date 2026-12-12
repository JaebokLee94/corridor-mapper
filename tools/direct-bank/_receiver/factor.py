"""Range-only causal registration of local mirror planes. FP32 on CPU or CUDA.
p[B,T,N,2] is the current receiver's position in m, d[B,T,P] all direct ranges,
r[B,T,P,E] sorted echoes (zero padding), h[B] initial heading in rad. No wall or
route input. P=N(N-1)/2. Detection uses O(B*T*A*P*E) work and capped time chunks.
Overlay corrections in global coordinates and preserve the measured initial anchor.
"""
import math
from functools import lru_cache
import torch
from torch.nn import functional as F

LAGS=(1,4,12,28)

def rotate(x,theta):
    a,b=x.unbind(-1)
    c,s=theta.cos(),theta.sin()
    return torch.stack((a*c-b*s,a*s+b*c),-1)

def unit(theta):
    return torch.stack((theta.cos(),theta.sin()),-1)

def plane_atoms(mid,diff,k,theta):
    # Oriented plane n.x=b, with vehicles on n.x<=b. Image reflection gives
    # (b - n.p_i)(b - n.p_j)=(r_ij²-d_ij²)/4. Opposite normals complete 2π.
    normal=unit(theta)
    midproj=normal@mid.transpose(-1,-2)
    delta=normal@diff.transpose(-1,-2)
    root=(delta[...,None].square()+k[:,None]).clamp_min(.01).sqrt()
    return midproj[...,None]+root

def detect(rel,d,r):
    # Flatten independent scans. The peak angle grid is only an initializer.
    n=rel.size(1); batch=rel.size(0); device=rel.device
    i,j=torch.triu_indices(n,n,1,device=device)
    mid=(rel[:,i]+rel[:,j])*.5
    half=(rel[:,i]-rel[:,j])*.5
    ok=(r>d[...,None]) & (r>0); k=(r.square()-d[...,None].square())*.25
    na,nb,nh=40,144,6
    theta=(torch.arange(na,device=device,dtype=d.dtype)*(2*math.pi/na))[None].expand(batch,-1)
    atoms=plane_atoms(mid,half,k,theta)
    # Bin axis -32..111 m in centered coordinates; overflow cannot create edge votes.
    u=atoms+32;idx=u.floor().long();frac=u-idx
    valid=(ok[:,None] & (u>=0)&(u<nb-1)).flatten(-2)
    idx=idx.flatten(-2).clamp(0,nb-2);frac=frac.flatten(-2)
    hist=d.new_zeros(batch,na,nb)
    hist.scatter_add_(-1,idx,(1-frac)*valid)
    hist.scatter_add_(-1,idx+1,frac*valid)
    filt=hist.new_tensor([.15,.6,1.,.6,.15]).reshape(1,1,5)
    hist=F.conv1d(hist.reshape(-1,1,nb),filt,padding=2).view(batch,na,nb)
    angles=[]; offsets=[]; peak=[]
    slots=torch.arange(na,device=device).view(1,-1,1)
    bins=torch.arange(nb,device=device).view(1,1,-1)
    for _ in range(nh):
        val,flat=hist.flatten(1).max(1)
        ai=flat//nb; bi=flat%nb
        angles.append(ai*d.new_tensor(2*math.pi/na));offsets.append(bi.to(d.dtype)-32);peak.append(val)
        ad=(slots-ai[:,None,None]).abs()
        nearby=(torch.minimum(ad,na-ad)<=3) & ((bins-bi[:,None,None]).abs()<=5)
        hist=hist.masked_fill(nearby,0)
    a,b,amplitude=[torch.stack(v,-1) for v in (angles,offsets,peak)]
    for scale in (2.2,1.35,.9):
        normal=unit(a); tangent=unit(a+math.pi/2)
        mproj=normal@mid.transpose(-1,-2)
        dproj=normal@half.transpose(-1,-2)
        rad=(k[:,None]+dproj[...,None].square()).clamp_min(.01).sqrt()
        atom=mproj[...,None]+rad
        residual=(atom-b[...,None,None]).masked_fill(~ok[:,None],1.e3)
        ix=residual.abs().argmin(-1,keepdim=True)
        signed=residual.gather(-1,ix).squeeze(-1)
        deriv=tangent@mid.transpose(-1,-2)+(tangent@half.transpose(-1,-2))*dproj/rad.gather(-1,ix).squeeze(-1)
        w=(1+(signed/scale).square()).reciprocal().square()*ok.any(-1)[:,None]
        total=w.sum(-1).clamp_min(1.e-5)
        dm=(w*deriv).sum(-1)/total; zm=(w*signed).sum(-1)/total
        centered=deriv-dm[...,None]
        info=(w*centered.square()).sum(-1)/total
        da=(-(w*centered*(signed-zm[...,None])).sum(-1)/(total*(info+.9))).clamp(-.12,.12)
        db=(zm+dm*da).clamp(-2.5,2.5)
        if scale!=.9:
            a=a+da;b=b+db
    # Pack continuous per-pair support and matched sorted peak indices for association.
    evidence=w*amplitude.gt(0)[...,None]
    support=evidence.sum(-1)/n
    strength=(support/(.65+support))*((info+.2)/(info+1.5))
    return unit(a),b,evidence,ix.squeeze(-1),strength,info

def scans(p,d,r,h):
    c=p.mean(2)
    local=rotate(p-c[:,:,None],-h[:,None,None])
    bt=p.shape[:2]
    vals=[detect(*parts) for parts in zip(*(x.flatten(0,1).split(96) for x in (local,d,r)))]
    n,b,w,ix,conf,info=[torch.cat(g).reshape(*bt,*g[0].shape[1:]) for g in zip(*vals)]
    return rotate(c-c[:,:1],-h[:,None]),n,b,w,ix,conf,info

def lag(x,k):
    return x.index_select(1,(torch.arange(x.size(1),device=x.device)-k).clamp_min(0))

def correspondences(bank,k,mode):
    c,n,b,w,ix,conf,info=bank
    old=lag(n,k);oldb=lag(b,k)
    # Rows are current planes, columns past planes. The exact link holds for one static line.
    dot=n@old.transpose(-1,-2)
    cross=n[...,0,None]*old[...,None,:,1]-n[...,1,None]*old[...,None,:,0]
    yaw=torch.atan2(cross,dot)
    dc=c-lag(c,k)
    offset=oldb[...,None,:]-b[...,:,None]-(dc[...,None,:]*old).sum(-1)[...,None,:]
    common=w[...,None,:]*lag(w,k)[...,None,:,:]
    same=(ix[...,None,:]==lag(ix,k)[...,None,:,:])
    overlap=(common*(.4+.6*same)).sum(-1)/(w.sum(-1)[...,None]*lag(w,k).sum(-1)[...,None,:]).clamp_min(.01).sqrt()
    quality=conf[...,None]*lag(conf,k)[...,None,:]
    geom=-(yaw/.5).square()*.5-torch.log1p((offset/(2.+.25*dc.norm(dim=-1)[...,None,None])).square())
    logits=geom+2.5*overlap
    if mode=='geometry':logits=geom
    if mode=='uniform':logits=torch.zeros_like(logits)
    score=logits+torch.log(quality.clamp_min(1.e-8))
    links=(torch.softmax(score,-1)*torch.softmax(score,-2)).sqrt()
    if mode=='broken':
        # Permute candidate identities after association; measurements, fits and marginals are unaltered.
        links=links.roll(2,-1)
    weight=links*quality
    return old,oldb,offset,yaw,overlap,weight

def edge(bank,k,mode):
    c,n,b,w,ix,conf,info=bank
    old,oldb,offset,yaw,overlap,weight=correspondences(bank,k,mode)
    s=old.unsqueeze(-3).expand(*offset.shape,2)
    eye=torch.eye(2,dtype=c.dtype,device=c.device)
    gram=(s[...,None]*s[...,None,:]*weight[...,None,None]).sum((-3,-4))
    rhs=(s*(weight*offset.clamp(-12.,12.))[...,None]).sum((-2,-3))
    ridge=.015+.1*weight.sum((-1,-2))
    trans=torch.linalg.solve(gram+ridge[...,None,None]*eye,rhs[...,None]).squeeze(-1)
    yawweight=weight*(info[...,None]*lag(info,k)[...,None,:]).clamp_min(0).sqrt().clamp_max(10)
    turn=(yawweight*yaw.clamp(-.8,.8)).sum((-1,-2))/(1.+yawweight.sum((-1,-2)))
    scale=weight.sum((-1,-2));matched=((overlap*weight).sum((-1,-2))/(scale+.001))
    nonparallel=torch.linalg.det(gram)/(gram.diagonal(dim1=-2,dim2=-1).sum(-1).square()+1.e-6)
    static_residual=(oldb[...,None,:]-b[...,:,None]).abs()
    features=torch.stack([scale,matched,nonparallel,(yaw.abs()*weight).sum((-1,-2))/(scale+.001),
                          (offset.abs()*weight).sum((-1,-2))/(scale+.001),
                          (static_residual*weight).sum((-1,-2))/(scale+.001)],-1)
    return torch.cat([trans,turn[...,None]],-1),features

@lru_cache(maxsize=64)
def causal_matrix(steps,memory,device,dtype):
    # Green function of z[t]=measurement[t]+mean_k exp(-k/tau)*z[t-k], z[0]=0.
    kernel=[1.]
    for t in range(1,steps):
        kernel.append(sum(kernel[t-k]*math.exp(-k/memory) for k in LAGS if k<=t)/len(LAGS))
    index=torch.arange(steps,device=device)
    delta=index[:,None]-index[None,:]
    return torch.as_tensor(kernel,device=device,dtype=dtype)[delta.clamp_min(0)]*((delta>=0)&(index[None,:]>0))

def fuse(edges,memory):
    z=torch.stack(edges).mean(0)
    return causal_matrix(z.size(1),memory,z.device,z.dtype)@z

def apply_delta(p,z,h):
    c=p.mean(2,True)
    rot=rotate(p-c,z[...,2,None])
    delta=rotate(z[...,:2],h[:,None])
    q=torch.where(z.abs().amax(-1)[...,None,None]>0,rot+c+delta[:,:,None],p)
    return torch.cat([p[:,:1],q[:,1:]],1)

def proposals(bank,mode):
    edges,qualities=zip(*(edge(bank,k,mode) for k in LAGS))
    summary=torch.stack(qualities,2)
    features=torch.cat((summary.mean(2),summary[:,:,0]),-1)
    z=torch.stack([fuse(edges,tau) for tau in (3,18,90)],-2)
    return z,torch.asinh(features)

def correction(z,x,settings):
    if 'weights' in settings:
        weights=z.new_tensor(settings['weights'])
        bias=z.new_tensor(settings['bias'])
        # Separate XY and angle coefficients. No additive pose bias: without
        # a plane-derived motion residual the correction is exactly zero.
        gate=(x@weights.T+bias).tanh().reshape(*x.shape[:-1],3,2)
        gate=torch.stack((gate[...,0],gate[...,0],gate[...,1]),-1)
        return (z*gate).sum(-2)*settings['gain']
    use=(3,18,90).index(settings['memory'])
    return z[...,use,:]*z.new_tensor(settings['gain'])

def apply(p,d,r,h,settings):
    if p.size(1)<=1 or not settings:return p
    bank=scans(p,d,r,h)
    z,x=proposals(bank,settings.get('mode','associated'))
    return apply_delta(p,correction(z,x,settings),h)
