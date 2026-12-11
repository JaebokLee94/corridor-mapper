"""Causal registration of similar measured range packets for one rigid fleet.
FP32 p[B,T,N,2], d[B,T,P], r[B,T,P,E] in metres; initial V1 heading h[B] in rad.
A repeated local wall signature can indicate a stopped fleet, but flat-wall echoes
can recur during motion. Learn the gain of each candidate closure on training data.
One observation packet per pair, O(B*T*P*E*L); never form a path-by-path T² array.
"""
from functools import lru_cache
import math
import torch
from torch import nn
from torch.nn import functional as F
if __package__:
    from . import proplink, load_weights
else:
    from robust_runtime._receiver import proplink
LAGS=(1,3,8,16,30)
def lag(x,k):
    return x.index_select(1,(torch.arange(x.size(1),device=x.device)-k).clamp_min(0))
def descriptors(p,d,r,h,echo=True):
    c=p.mean(2); xy=proplink.rotate(c-c[:,:1],-h[:,None])
    q=proplink.rotate(p-c[:,:,None],-h[:,None,None]); first=r[...,0]
    echoes=(r>0).sum(-1); radius=q.square().sum(-1).mean(2).clamp_min(.25).sqrt()
    if not echo: first=first*0; echoes=echoes*0
    history=[]; motions=[]; activations=[]
    step=xy-lag(xy,1); sqstep=step.square().sum(-1,True).sqrt()
    for k in LAGS:
        past=lag(q,k); a=lag(first,k); card=lag(echoes,k); valid=(echoes>0)&(card>0)
        sim=(q*past).sum((-1,-2)); cross=(past[...,0]*q[...,1]-past[...,1]*q[...,0]).sum(2)
        angle=torch.atan2(cross,sim)
        diff=d-lag(d,k); e=first-a
        hit=valid.sum(-1,True).clamp_min(1)
        er=(e.square().clamp_max(144)*valid).sum(-1,True)/hit
        dr=diff.square().clamp_max(144).mean(-1,True)
        activity=(er/2+dr/2).clamp_min(0)
        unchanged=(valid.float().mean(-1,True)/(1+(activity/1.2).square()))
        activations.append(unchanged)
        span=xy-lag(xy,k)
        motions.append(torch.cat([span,angle[...,None]],-1))
        cov=(q-past).square().sum(-1).mean(2,True)
        v=torch.cat([span/math.sqrt(k),angle[...,None],(er+1e-6).sqrt(),(dr+1e-6).sqrt(),
            valid.float().mean(-1,True),(echoes-card).abs().float().mean(-1,True),
            diff.abs().mean(-1,True),(e.clamp(-12,12)*valid).sum(-1,True)/hit,
            (cov+1e-6).sqrt(),unchanged],-1)
        history.append(torch.asinh(v))
    inp=torch.cat([*history,step,sqstep,radius[...,None]/10],-1)
    return inp,torch.stack(motions,2),torch.cat(activations,-1),radius

class Repeat(nn.Module):
    def __init__(self,kind):
        super().__init__()
        self.kind=kind
        self.cell=nn.GRU(59,32,batch_first=True)
        self.gains=nn.Linear(32,3*len(LAGS)+3)
        nn.init.zeros_(self.gains.weight);nn.init.zeros_(self.gains.bias)
    def forward(self,pack):
        x,m,match,radius=pack
        if self.kind=='physical':
            near=match[...,[1,2]].amin(-1)
            damp=((near-.80)/.20).clamp(0,1)
            inc=-damp[...,None]*m[:,:,0]
            return inc.cumsum(1)
        b,t=x.shape[:2]
        gains=self.gains(self.cell(x)[0]).tanh().view(b,t,-1,3)
        # The signed gain can shorten, reverse, or lengthen an estimated step.
        # The accumulated term carries measured stops past the time of restart.
        seq=(gains[:,:,:-1]*m/(len(LAGS)**.5)).sum(2)
        inc=gains[:,:,-1]*m[:,:,0]
        return seq+inc.cumsum(1)
@lru_cache(None)
def model(kind,device):
    m=Repeat(kind)
    if kind!='physical':
        ck=load_weights('models/attrepeat-'+kind+'.pt') if __package__ else torch.load('attrepeat-'+kind+'.pt',weights_only=True,map_location='cpu')
        m.load_state_dict(ck)
    return m.to(device).eval()
def delta(p,d,r,h,cfg):
    kind=cfg['kind']; signals=descriptors(p,d,r,h,echo=kind!='noecho')
    z=model(kind,str(p.device))(signals)
    z=z*cfg['gain']
    return torch.cat([proplink.rotate(z[...,:2],h[:,None]),z[...,2:].clamp(-2.,2.)],-1)
def apply(p,d,r,h,cfg):
    if not cfg or p.size(1)==1:return p
    z=delta(p,d,r,h,cfg)
    q=torch.where(z.abs().amax(-1)[...,None,None]>0,proplink.act(p,z),p)
    return torch.cat([p[:,:1],q[:,1:]],1)
