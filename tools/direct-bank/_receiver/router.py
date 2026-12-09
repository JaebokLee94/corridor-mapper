from . import load_weights, DEVICE
import torch
from torch import nn
from torch.nn import functional as F
from . import expert
from .net import stress_refine

class History(nn.Module):
    def __init__(self,kind,width=96):
        super().__init__()
        self.kind=kind
        self.embed=nn.Sequential(nn.Linear(299,width),nn.LayerNorm(width),nn.SiLU(),nn.Dropout(.1))
        if kind=='conv':
            self.body=nn.ModuleList([nn.Sequential(nn.Conv1d(width,width,3,dilation=k),nn.SiLU(),nn.Dropout(.08),nn.Conv1d(width,width,1)) for k in (1,2,4,8,16,32)])
        else:
            self.body=nn.GRU(width,width,batch_first=True)
            if kind=='attn':
                self.att=nn.MultiheadAttention(width,4,batch_first=True,dropout=.05)
                self.norm=nn.LayerNorm(width)
        self.head=nn.Sequential(nn.Linear(width,80),nn.SiLU(),nn.Linear(80,22))
    def forward(self,x):
        u=self.embed(x)
        if self.kind=='conv':
            u=u.transpose(1,2)
            for layer in self.body:
                u=u+layer(F.pad(u,(2*layer[0].dilation[0],0)))
            u=u.transpose(1,2)
        else:
            u=self.body(u)[0]
            if self.kind=='attn':
                mask=torch.ones((x.shape[1],)*2,dtype=torch.bool,device=x.device).triu(1)
                u=self.norm(u+self.att(u,u,u,attn_mask=mask,need_weights=False)[0])
        q=self.head(u)
        # Independent convex combinations keep large expert failures from
        # dominating the solution. The residual head estimates signed bias.
        weights=q[...,:18].unflatten(-1,(6,3)).softmax(-2)
        adjustment=q[...,18:20] if self.kind!='mix' else q[...,18:20]*0
        return weights,adjustment,q[...,20],q[...,21]

def readout(params,c,shape):
    w,offset,still,risk=params
    center=(w[...,:2]*c).sum(-2)+offset
    # At t0 the translation is exactly minus V1's inferred relative position.
    c0=(w[:,:1,:,2,None]*c[:,:1]).sum(-2)
    center=torch.cat((c0,center[:,1:]),1)
    rel=(w[:,:,None,:,2,None]*shape).sum(-2)
    return center,rel

def infer(values,group,strength=None,s=None,mask='old'):
    x,z,ref,sign,dup=values
    c=z.mean(2)
    a=[m(x) for m in group]
    params=[torch.stack(b).mean(0) for b in zip(*a)]
    center,rel=readout(params,c,z-c.unsqueeze(2))
    if strength and s is not None:
        rel=stress_refine(rel,s['d'],strength)
    p=rel+center.unsqueeze(2)
    p[:,0]-=p[:,0,:1].clone()
    if mask=='old':return expert.gather(p,ref)
    return expert.resume(p,dup | (params[2]>0) if mask=='net' else dup)

def restore(name):
    state=load_weights('models/'+name+'.pt')
    net=History(state['kind']).to(DEVICE)
    net.load_state_dict(state['weights'])
    return net.eval()
