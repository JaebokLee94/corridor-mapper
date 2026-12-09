from . import load_weights, DEVICE
import torch
from torch import nn
from .graph import Graph, observations, initial_frame
from .infer import predict

def cues(s,e):
    # Causal cross-frame matching across unordered echoes. O(BTPK²), K<=6.
    # A persistent link returns the nearest range, not necessarily the same rank.
    r=s['r'];d=s['d'];count=e['count']
    z=[]
    for lag in (1,3,8,16):
        def old(a):
            return torch.cat((a[:,:1].expand(-1,min(lag,a.shape[1]),*a.shape[2:]),a[:,:-lag]),1)
        a=old(r)
        valid=(r>0)&(a[...,0:1]>0)
        v=(r.unsqueeze(-1)-a.unsqueeze(-2)).abs().masked_fill(a.unsqueeze(-2)==0,1e4).amin(-1)
        v=v.clamp_max(5.)*valid
        den=valid.sum((2,3)).clamp_min(1)
        dx=(d-old(d)).abs().clamp_max(6.)
        gap=(count-old(count)).abs()
        first=(a[...,0]-r[...,0]).clamp(-5,5)*valid[...,0]
        z+=[dx.mean(-1),dx.square().mean(-1).sqrt(),gap.mean(-1),(gap>0).float().mean(-1),
            first.mean(-1),first.abs().mean(-1),first.square().mean(-1).sqrt(),
            v.sum((2,3))/den,(v.square().sum((2,3))/den).sqrt(),((v>1.2).sum((2,3))/den)]
    return torch.stack(z,-1).clamp(-10,10)

class Travel(nn.Module):
    def __init__(self,change):
        super().__init__()
        self.base=Graph()
        self.change=change
        if change:
            self.cross=nn.GRU(44,64,batch_first=True)
            self.out=nn.Sequential(nn.Linear(64,32),nn.SiLU(),nn.Linear(32,2))
            nn.init.zeros_(self.out[-1].weight);nn.init.zeros_(self.out[-1].bias)
    def forward(self,s,e,h,n):
        x,g=observations(s,e,n)
        a,side=initial_frame(h)
        q,c,delta,offset,logit=self.base(x,g,a)
        if self.change:
            dx=delta.diff(dim=1,prepend=delta[:,:1])
            extra=torch.cat((cues(s,e),dx,offset/5),-1)
            o=self.out(self.cross(extra)[0])
            corr=o[...,0].cumsum(1)+o[...,1]
            c=c.clone();c[...,0]+=corr-corr[:,:1]
        return q,c,logit

@torch.no_grad()
def estimate(model,s,e,h,n):
    q,c,l=model(s,e,h,n)
    return predict((q+c.unsqueeze(2),l),s,'heading',h,.5)[0]

def restore(name):
    ck=load_weights('models/'+name+'.pt')
    m=Travel(ck['change']).to(DEVICE)
    m.load_state_dict(ck['state'])
    return m.eval()
