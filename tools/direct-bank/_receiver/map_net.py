import torch
from torch import nn

def project(p,r):
    # Inputs [B,T,N,2] poses and [B,T,P,K] unordered echoes.
    # Solve the upper branch of (z-mu)' S^{-1} (z-mu) = 1 at each x.
    # Work in chunks of B scenes to limit O(B x 501 x T x P) scratch storage.
    b,t,n,_=p.shape
    i,j=torch.triu_indices(n,n,1,device=p.device)
    a=p[:,:,i].flatten(1,2)
    c=p[:,:,j].flatten(1,2)
    lo=p[...,0].amin((1,2))
    hi=p[...,0].amax((1,2))
    x=((lo+hi)/2)[:,None]+torch.arange(-250,251,device=p.device)*.5
    out=[]
    for path in [0,1]:
        z=r[...,path].flatten(1,2)
        dx,dy=(a-c).unbind(-1)
        mx,my=((a+c)/2).unbind(-1)
        minor=(z.square()-dx.square()-dy.square())/4
        xx=(minor+.25*dx.square()).clamp_min(.0001)
        u=x[:,:,None]-mx[:,None]
        valid=((minor>0)[:,None] & (u.square()<.97*xx[:,None]))
        f=(1-u.square()/xx[:,None]).clamp_min(0).sqrt()
        height=z*.5*(minor.clamp_min(0)/xx).sqrt()
        y=my[:,None]+(dx*dy*.25/xx)[:,None]*u+height[:,None]*f
        count=valid.sum(2)
        sorted_y=y.masked_fill(~valid,-1e6).sort(2,descending=True).values
        fractions=p.new_tensor([.0,.005,.01,.025,.05,.1,.2,.4,.6])
        index=((count-1).clamp_min(0).unsqueeze(2)*fractions).round().long()
        v=sorted_y.gather(2,index)
        if path==0:
            base=torch.where(count>0,v[...,3],p[...,1].mean((1,2))[:,None])
            mask=(x>=lo[:,None]-2)&(x<=hi[:,None]+2)&(count>0)
        out += [torch.where(count.unsqueeze(-1)>0,(v-base.unsqueeze(-1))/4,0),
                count.log1p().unsqueeze(-1)/5]
    for distance in [1,4,12]:
        for sign in [-1,1]:
            z=base.roll(sign*distance,1)
            out.append(((z-base)/4).unsqueeze(-1))
    return x,base,mask,torch.cat(out,-1).clamp(-5,5)

class Wall(nn.Module):
    def __init__(self):
        super().__init__()
        self.body=nn.Sequential(nn.Conv1d(26,64,5,padding=2),nn.SiLU(),
               nn.Conv1d(64,64,5,padding=2),nn.SiLU(),nn.Dropout(.1),
               nn.Conv1d(64,48,7,padding=6,dilation=2),nn.SiLU(),
               nn.Conv1d(48,32,5,padding=2),nn.SiLU(),nn.Conv1d(32,1,1))
    def forward(self,z):
        return self.body(z.transpose(1,2)).squeeze(1)*4
