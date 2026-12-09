from functools import lru_cache
from . import load_weights, DEVICE
import torch
from torch import nn
from .beam import support, before

LAGS=(1,2,4,8,16,32,64,128)

def side(h):
    return torch.where(h.cos()<0,-1.,1.)

def descriptors(p,s,e,h):
    # Local coordinate reflection cancels a global x-reflection of poses+bearing.
    p=p*torch.stack([side(h),torch.ones_like(h)],-1)[:,None,None]
    c=p.mean(2);q=p-c[:,:,None]
    r,d=s['r'],s['d']
    count=e['count']
    i,j=torch.triu_indices(p.shape[2],p.shape[2],1,device=p.device)
    normals,height,cost,live=support(q,r)
    def mean(x):return x.float().mean(-1)
    def rms(x):return x.square().mean(-1).sqrt()
    obs=torch.stack([mean(d)/12,mean(count)/3,mean(r[...,0])/42,mean(e['max'])/70,
        rms(q[...,0])/5,rms(q[...,1])/5,mean(q[...,0]*q[...,1])/25,
        h.sin()[:,None].expand_as(c[...,0]),torch.ones_like(c[...,0])/p.shape[2]],-1)
    rows=[]
    for lag in LAGS:
        old=lambda z:before(z,lag)
        dc=c-old(c);dq=q-old(q)
        # Correspondence-free symmetric range set similarity. Missing paths
        # enter as topology changes; never compare against zero padding.
        a=old(r)
        m=r.unsqueeze(-1)-a.unsqueeze(-2)
        live_r=(r>0)&(a[...,0:1]>0);live_a=(a>0)&(r[...,0:1]>0)
        m=m.abs().masked_fill((r.unsqueeze(-1)==0)|(a.unsqueeze(-2)==0),1.e4)
        z=torch.cat([m.amin(-1)*live_r,m.amin(-2)*live_a],-1).flatten(2)
        card=(live_r.sum((-1,-2))+live_a.sum((-1,-2))).clamp_min(1)
        corr=[(torch.exp(-.5*(z/sigma).square())-1).sum(-1)/card for sigma in (.45,1.5,4.)]
        # Compare upper ellipse supports across scans and marginalize unknown
        # tangent normal. Gradient and curvature are along x, conditioned on the
        # proposal's y and within-formation changes. Cauchy downweights switches.
        dz=height-old(height)+(dc@normals.T).unsqueeze(2)
        weight=(-4*(cost+old(cost))).softmax(-1)*(live&old(live))
        soft=weight/(1+(dz/.9).square())
        jac=normals[:,0]
        J=(soft*jac.square()).sum(-1)
        g=(soft*dz*jac).sum(-1)
        support_stats=torch.cat([(-g/(.06+J)),J,soft.sum(-1),(weight*dz.abs().clamp_max(6)).sum(-1)],-1)
        # Remove known changes in proposal shape before correlating first echoes.
        dr=(r[...,0]-a[...,0])*live_r[...,0]
        mid=(dq[:,:,i]+dq[:,:,j])
        z0=(dr+mid[...,1])*live_r[...,0]
        v=d-old(d);drop=(count-old(count))
        mxy=q[:,:,i]+q[:,:,j]
        alt=(e['max']-old(e['max'])).abs().clamp_max(8)
        f=[dc[...,0].asinh(),dc[...,1].asinh(),rms(dq[...,0]),rms(dq[...,1]),mean(v.abs()),rms(v),mean(drop.abs()),mean(drop!=0),mean(drop),
            mean(dr.clamp(-7,7)),mean(dr.abs().clamp_max(7)),rms(dr.clamp(-7,7)),
            mean(z0.clamp(-7,7)),rms(z0.clamp(-7,7)),mean(alt),mean((v.abs()<.6)),
            mean(mxy[...,0]*z0.clamp(-6,6))/15,mean(mxy[...,1]*z0.clamp(-6,6))/15,
            mean((dr.abs()<.5)&live_r[...,0]),mean((dr.abs()>2)&live_r[...,0]),*corr]
        rows.append(torch.cat([torch.stack(f,-1),support_stats],-1))
    return torch.cat((obs,torch.cat(rows,-1)),-1).clamp(-8,8)

def origins(t,dev):
    return (torch.arange(t,device=dev)[:,None]-torch.tensor(LAGS,device=dev)).clamp_min(0)

def solve(delta,logits,local=None):
    # At t, minimize sum_k w_k (x_t - x_{t-k} - measured_dx_k)^2.
    # Already-issued positions stay fixed. The t=0 equation is x_0=0.
    b,t,l=delta.shape
    src=origins(t,delta.device)
    w=logits.softmax(-1)
    w=w*(torch.arange(t,device=delta.device)>0)[None,:,None]
    if local is not None:
        # Add a competing measurement at t rather than forcing error
        # integration across unsupported intervals. Relative weight 1.
        w=w*.5
    A=delta.new_zeros(b,t,t).scatter_add(2,src[None].expand(b,-1,-1),-w)
    rhs=(w*delta).sum(-1,True)
    if local is not None:rhs=rhs+.5*(local-local[:,:1])[...,None]
    return torch.linalg.solve_triangular(A,rhs,upper=False,unitriangular=True).squeeze(-1)

class Lag(nn.Module):
    def __init__(self,kind='lag'):
        super().__init__()
        self.kind=kind
        self.embed=nn.Sequential(nn.Linear(9+len(LAGS)*31,128),nn.SiLU(),nn.LayerNorm(128))
        self.gru=nn.GRU(128,96,batch_first=True)
        self.head=nn.Sequential(nn.Linear(96*2+31,64),nn.SiLU(),nn.Linear(64,3))
        self.scale=nn.Linear(96,3)
    def forward(self,x):
        b,t=x.shape[:2];ix=origins(t,x.device)
        if self.kind=='lagblind':
            # Remove all proposal-specific channels, keeping raw sensor features.
            h=x[...,:9].clone();h[...,4:7]=0
            f=x[...,9:].reshape(b,t,len(LAGS),31).clone()
            f[...,:4]=0;f[...,12:14]=0;f[...,16:18]=0;f[...,23:]=0
            x=torch.cat((h,f.flatten(-2)),-1)
        edge=x[...,9:].reshape(b,t,len(LAGS),31)
        feat=self.gru(self.embed(x))[0]
        shared=torch.cat((feat[:,:,None].expand(-1,-1,len(LAGS),-1),feat[:,ix],edge),-1)
        heads=self.head(shared)
        # Long-interval evidence is a sum of local signed estimates plus a
        # learned interval-specific endpoint correction. No velocity constraint.
        step,offset,hold=self.scale(feat).unbind(-1)
        anchored=self.kind in ('laganchor','lagepoch')
        value=(step if anchored else step.cumsum(1))+offset
        inc=value[:,:,None]-value[:,ix]
        delta=inc+heads[...,0]
        precision=-heads[...,1].clamp(-4.,5.)
        logits=precision+heads[...,2]
        return solve(delta,logits,offset if anchored else None),delta,precision,hold

@lru_cache(None)
def restore(device,tag='lag'):
    models=[]
    for ck in load_weights('models/'+tag+'.pt'):
        m=Lag(ck['kind']).to(device)
        m.load_state_dict(ck['weights']);models.append(m.eval())
    return models

def apply(p,h,delta,hold,gain=1.,limit=.5):
    q=p.clone()
    q[...,0]+=(gain*delta*side(h)[:,None])[...,None]
    # Preserve static reports from the input. A positive stop score can
    # additionally reuse an earlier report, no clamping on nonstatic moves.
    same=(p==before(p,1)).all((-1,-2))
    t=torch.arange(p.shape[1],device=p.device)[None].expand_as(same)
    refs=torch.where(same|(hold>limit),0,t).cummax(1).values
    return q.gather(1,refs[...,None,None].expand_as(q))

@torch.no_grad()
def correct(p,s,e,h,tag='lagpair',gain=1.,limit=.5):
    """Hybrid3 in, corrected track out. 'lagpair' is the conservative dev choice.
    The range-only branch produces displacement, not a position measurement.
    Its static score permits holding an earlier estimate under noisy repeats.
    """
    pair=tag in ('lagpair','lagstrong')
    models=restore(p.device,'lagepoch' if pair else tag)
    if pair:raw=restore(p.device,'lagblind')[0]
    out=[]
    for ix in torch.arange(len(h),device=p.device).split(32):
        a,v=[{k:z[ix] for k,z in packet.items()} for packet in (s,e)]
        x=descriptors(p[ix],a,v,h[ix])
        results=[m(x) for m in models]
        dx=torch.stack([u[0] for u in results]).mean(0)
        if tag=='lagblind':
            z=p[ix,...,0].mean(-1)
            dx=dx-(z-z[:,:1])*side(h[ix])[:,None]
        hold=torch.stack([u[3].sigmoid() for u in results]).mean(0)
        if pair:
            raw_dx,_,_,sta=raw(x)
            z=p[ix,...,0].mean(-1)
            raw_error=raw_dx-(z-z[:,:1])*side(h[ix])[:,None]
            a,b=(.5,.1) if tag=='lagpair' else (1.,.15)
            dx=a*dx+b*raw_error
            hold=sta.sigmoid()
        out.append(apply(p[ix],h[ix],dx,hold,gain,limit))
    return torch.cat(out)
