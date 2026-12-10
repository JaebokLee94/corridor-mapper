"""Predict a common SE(2) correction from histories of individual radio links.
p [B,T,N,2] and d,r [B,T,P], [B,T,P,E] are causal measurements or estimates.
Work O(B T P F), memory bounded by evaluating scene batches. Metres, radians.
"""
import torch
from torch import nn
from torch.nn import functional as F

def lag(x,k):
    t=x.shape[1]
    idx=(torch.arange(t,device=x.device)-k).clamp_min(0)
    return x.index_select(1,idx)

def rotate(q,h):
    c,s=h.cos(),h.sin()
    return torch.stack((c*q[...,0]-s*q[...,1],s*q[...,0]+c*q[...,1]),-1)

def encode(p,d,r,h):
    centre=p.mean(2)
    q=rotate(p-centre[:,:,None],-h[:,None,None])
    g=rotate(centre-centre[:,:1],-h[:,None])
    i,j=torch.triu_indices(p.size(2),p.size(2),1,device=p.device)
    midpoint=(q[:,:,i]+q[:,:,j])*.5
    chord=q[:,:,i]-q[:,:,j]
    unit=F.normalize(chord,dim=-1)
    # Even under swapping either link endpoint, signed for mirror rotations.
    axes=torch.stack([unit[...,0].square()-unit[...,1].square(),2*unit[...,0]*unit[...,1]],-1)
    live=(r>0)
    z=r[...,0]
    has=live[...,0]
    # Offset of a candidate specular plane for incidence perpendicular to chord.
    altitude=(z.square()-d.square()).clamp_min(0).sqrt()*.5
    alt=torch.where(has,altitude,0.)
    spread=torch.where(live[...,1],r[...,1]-z,0.)
    link=[midpoint/12,axes,d[...,None]/18,alt[...,None]/22,live.sum(-1,True)/3,spread[...,None]/8]
    context=[g/32,q.square().mean(2).sqrt()/8]
    for k in (1,4,12,32):
        scale=k**.5
        ok=has & lag(has,k)
        dh=torch.where(ok,alt-lag(alt,k),0.)/scale
        de=torch.where(ok,z-lag(z,k),0.)/scale
        dd=(d-lag(d,k))/scale
        link.extend([(midpoint-lag(midpoint,k))/scale,(axes-lag(axes,k)),dd[...,None],de[...,None],dh[...,None],ok[...,None]])
        context.append((g-lag(g,k))/scale)
    return torch.asinh(torch.cat(link,-1)),torch.asinh(torch.cat(context,-1))

class LinkNet(nn.Module):
    def __init__(self,lk,ctx,mode):
        super().__init__()
        self.mode=mode
        self.link=nn.Sequential(nn.Linear(lk,36),nn.SiLU(),nn.Linear(36,24),nn.SiLU())
        self.score=nn.Linear(24,3)
        self.history=nn.GRU(24*5+ctx,64,batch_first=True)
        self.out=nn.Sequential(nn.Linear(64,48),nn.SiLU(),nn.Linear(48,3))
        nn.init.zeros_(self.out[-1].bias)
        nn.init.zeros_(self.out[-1].weight)

    def forward(self,link,ctx,h):
        v=self.link(link)
        att=self.score(v).transpose(-1,-2).softmax(-1)
        pooled=torch.cat([(att@v).flatten(-2),v.amax(2),v.mean(2),ctx],-1)
        out=self.out(self.history(pooled)[0]).tanh()*ctx.new_tensor([20,16,.9])
        delta=torch.cat([rotate(out[...,:2],h[:,None]),out[...,2:]],-1)
        return torch.cat([0*delta[:,:1],delta[:,1:]],1)

def act(p,delta):
    c=p.mean(2,keepdim=True)
    q=c+rotate(p-c,delta[...,2,None])+delta[...,None,:2]
    return torch.cat([p[:,:1],q[:,1:]],1)

def predict(p,d,r,h,model,gain):
    return act(p,gain*model(*encode(p,d,r,h),h))
