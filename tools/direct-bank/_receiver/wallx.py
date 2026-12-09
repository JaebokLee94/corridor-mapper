from functools import lru_cache
import torch
from torch import nn
from . import hybrid
from .map_net import project, Wall
from .extension import spline

NB=23

A=49

def flip(z):
    z=z.flip(1)
    d=z[...,20:26].unflatten(-1,(3,2)).flip(-1).flatten(-2)
    votes=z[...,26:].unflatten(-1,(2,3,NB)).flip(-2).flatten(-3)
    return torch.cat([z[...,:20],d,votes],-1)

@torch.no_grad()
def votes(p,r,x,b):
    batch,t,n,_=p.shape
    i,j=torch.triu_indices(n,n,1,device=p.device)
    scene,k,q,rank=(r>0).nonzero(as_tuple=True)
    a,c=p[scene,k,i[q]],p[scene,k,j[q]]
    centre=(a+c)*.5
    chord=a-c
    # S = ((r²-|a-c|²) I + (a-c)(a-c)^T) / 4. For every normal u,
    # the ellipse tangent is at m+Su/sqrt(u^T S u). Never select an echo ID.
    ell=(r[scene,k,q,rank].square()-chord.square().sum(-1))[:,None]
    angle=torch.linspace(-1.32,1.32,A,device=p.device)
    ux,uy=angle.sin(),angle.cos()
    d=chord[:,0:1]*ux+chord[:,1:2]*uy
    rad=(ell+d.square()).clamp_min(1e-5).sqrt()
    xx=centre[:,0:1]+.5*(ell*ux+d*chord[:,0:1])/rad
    yy=centre[:,1:2]+.5*(ell*uy+d*chord[:,1:2])/rad
    # Within one packet: a locally planar reflection has approximately equal
    # n·z across links. Soft 0.6m normal-space bins marginalize noisy support.
    rel=centre-p.mean(2)[scene,k]
    u=(rel[:,0:1]*ux+rel[:,1:2]*uy+.5*rad)/.6+40
    cell=((scene*t+k)[:,None]*A+torch.arange(A,device=p.device))*240
    left=u.floor().clamp(0,238).long()
    w=(u-left).clamp(0,1)
    ok=(ell>0)&(u>=0)&(u<239)
    mass=x.new_zeros(batch*t*A*240)
    key=left+cell
    mass.scatter_add_(0,key.flatten(),((1-w)*ok).flatten())
    mass.scatter_add_(0,(key+1).flatten(),(w*ok).flatten())
    # Remove each echo's own contribution, preserving isolated measurements.
    evidence=(1-w)*mass[key]+w*mass[key+1]-(w.square()+(1-w).square())
    confidence=.3+1.8*(evidence.clamp_min(0)/len(i)).sqrt()
    along=(xx-x[scene,:1])*2
    idx=along.floor().long().clamp(0,499)
    live=ok&(along>0)&(along<500)
    # Vertical histogram in metres relative to the local envelope. Front
    # and later echo ranks vote separately, split into three slope ranges.
    group=(rank[:,None]>0).long()*3+1+torch.sign(angle)*(angle.abs()>.43)
    output=x.new_zeros(batch*501*6*NB)
    for off in [0,1]:
        col=idx+off
        h=(yy-b[scene[:,None],col])/.75+7
        weight=(1-(along-col).abs()).clamp_min(0)*live*confidence*(h>0)*(h<NB-1)
        y=h.floor().long().clamp(0,NB-2)
        dest=((scene[:,None]*501+col)*6+group.long())*NB+y
        f=(h-y).clamp(0,1)
        output.scatter_add_(0,dest.flatten(),(weight*(1-f)).flatten())
        output.scatter_add_(0,(dest+1).flatten(),(weight*f).flatten())
    return (output.view(batch,501,6*NB)/len(i)**.5).log1p()

@torch.no_grad()
def encode(p,r):
    x,b,valid,z=project(p,r)
    hist=votes(p,r,x,b)
    assert torch.isfinite(hist).all()
    return x,b,valid,torch.cat([z,hist],-1)

def blocks(p,r):
    step=4 if p.shape[2]>3 else 32
    for a,f in zip(p.split(step),r.split(step)):
        yield encode(a,f)

@lru_cache(None)
def original():
    return hybrid.get_model(Wall,'wall-shared')

def basewall(z,b,v):
    return spline(b+.5*(original()(z[...,:26])+original()(flip(z)[...,:26]).flip(1)),v)

class Readout(nn.Module):
    """Predict a height residual in metres from relative, local map features."""
    def __init__(self,channels=164):
        super().__init__()
        self.channels=channels
        layers=[nn.Conv1d(channels+1,64,1),nn.SiLU()]
        for d in (1,2,4,2,1):
            layers += [nn.Conv1d(64,64,5,dilation=d,padding=2*d),nn.SiLU()]
            if d==4:layers += [nn.Dropout(.1)]
        self.body=nn.Sequential(*layers,nn.Conv1d(64,1,1))
    def forward(self,z,delta):
        inputs=torch.cat([z[...,:self.channels],delta[...,None]/4],-1)
        return self.body(inputs.transpose(1,2)).squeeze(1)*3

def correction(model,z,delta):
    return .5*(model(z,delta)+model(flip(z),delta.flip(1)).flip(1))

@lru_cache(None)
def readout():
    return hybrid.get_model(Readout,'wallx')
