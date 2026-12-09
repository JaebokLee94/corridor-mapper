from . import load_weights, DEVICE
import torch
from torch import nn
from functools import lru_cache
from .beam import before

ANGLES=9

HOPS=(1,5,17)

def sign(h):
    return torch.stack([torch.where(h.cos()<0,-1.,1.),torch.ones_like(h)],-1)

def chart(p,h):
    return (p-p[:,:1,:1])*sign(h)[:,None,None]

def contacts(q,r):
    # For the upper-normal n=(sin a,cos a) with tangent t=(cos a,-sin a)
    # support H=n.m+sqrt(r²-(t.d)²)/2, and dH/dtheta=t.contact.
    ncar=q.shape[2]
    i,j=torch.triu_indices(ncar,ncar,1,device=q.device)
    a=torch.linspace(-1.2,1.2,ANGLES,device=q.device)
    n=torch.stack((a.sin(),a.cos()),1)
    t=torch.stack((a.cos(),-a.sin()),1)
    d=q[:,:,i]-q[:,:,j]
    m=(q[:,:,i]+q[:,:,j])*.5
    live=(r[...,:2]>d.norm(dim=-1,keepdim=True))[...,None]
    dt=(d@t.T).unsqueeze(3);dn=(d@n.T).unsqueeze(3)
    rad=(r[...,:2,None].square()-dt.square()).clamp_min(.001).sqrt()
    z=(m@n.T).unsqueeze(3)+.5*rad
    arm=(m@t.T).unsqueeze(3)+.5*dt*dn/rad
    count=live.sum(2).clamp_min(1)
    center=(z*live).sum(2)/count
    # Robust continuation of each rank family. Absent returns do not vote.
    for scale in (1.5,.65):
        residual=z-center.unsqueeze(2)
        w=live/(1+(residual/scale).square())
        den=w.sum(2).clamp_min(1.e-5)
        center=(w*z).sum(2)/den
    lever=(w*arm).sum(2)/den
    var=(w*(arm-lever.unsqueeze(2)).square()).sum(2)/den
    grad=(w*(arm-lever.unsqueeze(2))*(z-center.unsqueeze(2))).sum(2)/den
    reliable=live.sum(2)>0
    return n,t,center,lever,den/count*reliable,var.sqrt(),grad/(var+.5),reliable

@torch.no_grad()
def features(p,s,e,h):
    z=chart(p,h);c=z.mean(2);q=z-c[:,:,None]
    r,d=s['r'],s['d'];n,t,H,J,quality,width,rot,seen=contacts(q,r)
    x=n[:,0].expand_as(H)
    family=torch.arange(2,device=h.device,dtype=p.dtype)[None,None,:,None].expand_as(H)
    tokens=[x,n[:,1].expand_as(x),family,H/30,J/8,quality,width/6,rot*5]
    obs=e['count'].float()
    avg=lambda v:v.float().mean(-1)
    rms=lambda v:v.float().square().mean(-1).sqrt()
    ctx=[avg(d)/15,avg(obs)/4,avg(r[...,0])/50,avg(e['max'])/90,
         rms(q[...,0])/6,rms(q[...,1])/6,avg(q[...,0]*q[...,1])/25,
         h.sin()[:,None].expand_as(c[...,0]),torch.ones_like(c[...,0])/p.shape[2],
         q[:,:,0,0]/8,q[:,:,0,1]/8]
    for lag in HOPS:
        old=lambda a:before(a,lag)
        dc=c-old(c)
        # Match each present candidate against both prior ranks. Combine normal
        # residual, separation of contact points, and past soft inlier support.
        u=H.unsqueeze(3)-old(H).unsqueeze(2)+(dc@n.T)[:,:,None,None]
        v=J.unsqueeze(3)-old(J).unsqueeze(2)+(dc@t.T)[:,:,None,None]
        k=old(quality).unsqueeze(2)*seen.unsqueeze(3)
        w=k/((1+(u/.85).square())*(1+(v/5).square()))
        den=.02+w.sum(3)
        tokens.extend([w.sum(3),(w*u).sum(3)/den,(w*v).sum(3)/den/4,
                       (w*(rot.unsqueeze(3)-old(rot).unsqueeze(2))).sum(3)*5/den])
        diff=d-old(d)
        dr=(r[...,0]-old(r)[...,0])*((r[...,0]>0)&(old(r)[...,0]>0))
        zc=obs-old(obs)
        dq=q-old(q)
        ctx.extend([dc[...,0].asinh(),dc[...,1].asinh(),rms(dq[...,0]),rms(dq[...,1]),
                    avg(diff.abs()),rms(diff),avg(diff.abs()<.5),avg(zc.abs()),avg(zc!=0),
                    avg(dr.abs()<.5),avg(dr.abs().clamp_max(5)),avg(dr.clamp(-5,5)),
                    avg((e['max']-old(e['max'])).abs().clamp_max(8))])
    f=torch.stack(tokens,-1).flatten(2,3).clamp(-8,8)
    a=torch.stack(ctx,-1).clamp(-8,8)
    return f,a

def transform(p,h,out):
    # A rigid update preserves every pairwise direct range. At initialization
    # rotation is about V1. Later corrections pivot at the estimated centroid.
    z=chart(p,h)
    q=z-z.mean(2,keepdim=True)
    theta=out[...,2:3]/6
    sx,sy=q.unbind(-1)
    co,si=theta.cos()-1,theta.sin()
    change=torch.stack([co*sx-si*sy,si*sx+co*sy],-1)
    delta=change+out[:,:,None,:2]
    delta=torch.cat((change[:,:1]-change[:,:1,:1],delta[:,1:]),1)
    return p+delta*sign(h)[:,None,None]

class Model(nn.Module):
    def __init__(self,kind):
        super().__init__()
        self.kind=kind
        self.score=nn.Sequential(nn.Linear(20,24),nn.SiLU(),nn.Linear(24,20))
        self.project=nn.Sequential(nn.Linear(50+16*4+4*3,80),nn.LayerNorm(80),nn.SiLU(),nn.Dropout(.1))
        self.rnn=nn.GRU(80,80,batch_first=True)
        self.final=nn.Sequential(nn.Linear(80,64),nn.SiLU(),nn.Dropout(.08),nn.Linear(64,3))
    def forward(self,f,a):
        raw=self.score(f)
        score=raw[...,:4]
        prob=score.masked_fill(f[...,5:6]==0,-1.e4).softmax(-2)*(f[...,5:6]>0)
        if self.kind=='uniform':
            prob=(f[...,5:6]>0).float().expand_as(prob)/f.shape[2]
        # Aggregate compatible normal/Jacobian votes, retaining signed lag errors.
        axis=f[..., [0,1,4]]
        evidence=f[..., [9,13,17]]*f[..., [8,12,16]]
        pooled=prob.transpose(-1,-2)@raw[...,4:]
        moments=prob.transpose(-1,-2)@(axis*evidence.mean(-1,True))
        emb=self.project(torch.cat([a,pooled.flatten(2),moments.flatten(2)],-1))
        state=self.rnn(emb)[0]
        out=self.final(state)
        return out,prob

@lru_cache(None)
def restore(tag,device):
    ck=load_weights('models/'+tag+'.pt')
    m=Model(ck['kind']).to(device)
    m.load_state_dict(ck['state'])
    return m.eval()

@torch.no_grad()
def correct(p,s,e,h,tag='tangentSmall+tangentU',gain=(.25,.8,1.)):
    models=[restore(name,p.device) for name in tag.split('+')]
    result=[]
    for ix in torch.arange(len(p),device=p.device).split(24):
        a,b=[{k:v[ix] for k,v in packet.items()} for packet in (s,e)]
        f,c=features(p[ix],a,b,h[ix])
        out=torch.stack([model(f,c)[0] for model in models]).mean(0)
        q=transform(p[ix],h[ix],out*p.new_tensor(gain))
        same=(p[ix]==before(p[ix],1)).all((-1,-2))
        key=torch.arange(q.shape[1],device=p.device)[None].expand_as(same)
        ref=torch.where(same,0,key).cummax(1).values
        result.append(q.gather(1,ref[...,None,None].expand_as(q)))
    return torch.cat(result)
