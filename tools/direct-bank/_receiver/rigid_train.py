from . import load_weights, DEVICE
import torch
from torch import nn
from .rigid_features import features, direction
from .rigid import apply
from functools import lru_cache

class Calibrate(nn.Module):
    def __init__(self):
        super().__init__()
        self.embed=nn.Sequential(nn.Linear(105,80),nn.LayerNorm(80),nn.SiLU(),nn.Dropout(.08))
        self.gru=nn.GRU(80,80,batch_first=True)
        self.head=nn.Sequential(nn.Linear(160,64),nn.SiLU(),nn.Linear(64,3))
    def forward(self,x):
        a=self.embed(x)
        y,_=self.gru(a)
        d=self.head(torch.cat([a,y],-1))+.1*x[...,-3:]
        return torch.cat([torch.zeros_like(d[:,:1]),d[:,1:]],1)

def transform(p,h,d,gain=1.,rotate=1.):
    sign=direction(h)
    global_sign=torch.cat([sign,sign[:,:1]],1)
    q=apply(p,d*global_sign[:,None],gain,rotate)
    # Preserve exact repeats of an earlier estimate while processing the prefix.
    frozen=(p==torch.cat([p[:,:1],p[:,:-1]],1)).all((-1,-2))
    idx=torch.where(frozen,0,torch.arange(p.shape[1],device=h.device)).cummax(1).values
    return q.gather(1,idx[...,None,None].expand_as(q))

@lru_cache(None)
def load(name):
    m=Calibrate().to(DEVICE)
    m.load_state_dict(load_weights(f'models/{name}.pt'))
    return m.eval()

@torch.no_grad()
def predict(p,s,e,h,names,gain=1.,rotate=1.):
    a=features(p,s['r'],h)
    y=torch.stack([load(name)(a) for name in names]).mean(0)
    return transform(p,h,y,gain,rotate)
