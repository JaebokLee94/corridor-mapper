"""Fleet correction in V1's initial heading frame. Input poses [B,T,N,2]
and direct/echo ranges [B,T,P] / [B,T,P,E] (m) come from the same causal
receiver. Output is one signed planar rigid correction per frame, m and rad.
Cost O(B*T*P*12) for the angular scan. Chunk batches for N=10.
"""
import math
import torch
from torch import nn

def lag(x, k):
    return torch.cat([x[:,:1].expand(-1,min(k,x.shape[1]),*x.shape[2:]),x[:,:-k]],1)

def rotate(v, angle):
    x,y=v.unbind(-1)
    c,s=angle.cos(),angle.sin()
    return torch.stack([c*x-s*y,s*x+c*y],-1)

def act(p, delta):
    centre=p.mean(2,keepdim=True)
    out=centre+rotate(p-centre,delta[...,2,None])+delta[...,None,:2]
    return torch.cat([p[:,:1],out[:,1:]],1)

def features(p,d,r,heading):
    """Return a permutation-invariant float32 feature tensor [B,T,F].
    Independent pair constraints for a tangent plane give 4*h_i*h_j=r²-d².
    We robustly aggregate the resulting candidate wall offsets h across links.
    Differences in h over observed scans constrain centre motion along the
    candidate normal. A changing or poorly supported plane has smaller weight.
    """
    n=p.size(2)
    i,j=torch.triu_indices(n,n,1,device=p.device)
    rel=rotate(p-p.mean(2,keepdim=True),-heading[:,None,None])
    c=rotate(p.mean(2)-p[:,0].mean(1)[:,None],-heading[:,None])
    angle=torch.arange(12,device=p.device,dtype=p.dtype)*(math.tau/12)
    normal=torch.stack([angle.cos(),angle.sin()],-1)
    pi=rel[:,:,i]@normal.T
    pj=rel[:,:,j]@normal.T
    # The shortest echo can originate from another patch; its consistency
    # across links and across scans enters the likelihood below.
    echo=r[...,0]
    observed=(echo>d+.05)
    count=observed.sum(-1,True)
    q=(echo.square()-d.square()).clamp_min(0)
    h=((pi+pj)+((pi-pj).square()+q[...,None]).clamp_min(.001).sqrt())*.5
    valid=observed[...,None]
    mean=(valid*h).sum(2)/count.clamp_min(1)
    for _ in range(2):
        wt=valid/(1+((h-mean.unsqueeze(2))/1.2).square())
        mean=(wt*h).sum(2)/wt.sum(2).clamp_min(1.e-6)
    spread=(torch.log1p(((h-mean.unsqueeze(2))/1.2).square())*valid).sum(2)/count.clamp_min(1)
    support=(count>=2).float()
    mean=mean*support
    conf=((-2.5*spread).softmax(-1)*12).clamp_max(5)*support
    pieces=[c/30,rel.square().mean(2).sqrt()/8,(rel[...,0]*rel[...,1]).mean(2,keepdim=True)/50,
            d.mean(2,True)/18,d.std(2,keepdim=True,unbiased=False)/7,(torch.amax(d,2,True)-torch.amin(d,2,True))/20,
            (d-d[:,:1]).square().mean(2,True).sqrt()/8,rel[:,:,0]/12,
            (echo*observed).sum(2,True)/count.clamp_min(1)/40,observed.float().mean(2,True),
            (r>0).float().sum(3).mean(2,True)/3,
            mean/30,spread/2,conf/2]
    for k in (1,4,12):
        dc=c-lag(c,k)
        diff=d-lag(d,k)
        de=echo-lag(echo,k)
        both=observed&lag(observed,k)
        def echoavg(x):
            return (x*both).sum(2,True)/both.sum(2,True).clamp_min(1)
        scale=math.sqrt(k)
        # h(t)-h(t-k) + normal·(c(t)-c(t-k)) is zero for a static plane.
        err=mean-lag(mean,k)+dc@normal.T
        confidence=torch.minimum(conf,lag(conf,k))
        innovation=-(err/scale).clamp(-6,6)*confidence
        # Oriented direct range changes preserve the distribution of longitudinal
        # and lateral separation changes even when their raw means cancel.
        chord=rel[:,:,i]-rel[:,:,j]
        unit=chord/chord.norm(dim=-1,keepdim=True).clamp_min(.2)
        elong=(diff[...,None]*unit.square()).mean(2)
        mid=(rel[:,:,i]+rel[:,:,j])*.5
        near=(rel-lag(rel,k)).square().mean(2).sqrt()
        pieces.extend([dc/scale,diff.mean(2,True)/scale,diff.square().mean(2,True).sqrt()/scale,
                       elong/scale,near/scale,echoavg(de)/scale,echoavg(de.abs())/scale,
                       (both[...,None]*mid*de.clamp(-5*scale,5*scale)[...,None]).sum(2)
                        /both.sum(2,True).clamp_min(1)/10/scale,innovation])
    return torch.asinh(torch.cat(pieces,-1))

# The physical normal is sampled in V1's initial heading frame. The signed
# coefficients let either longitudinal and lateral displacement and yaw occur.
class MotionModel(nn.Module):
    def __init__(self,features_count,mode='history'):
        super().__init__()
        self.mode=mode
        self.embed=nn.Sequential(nn.Linear(features_count,72),nn.LayerNorm(72),nn.SiLU())
        self.history=nn.GRU(72,64,batch_first=True) if mode!='instant' else nn.Linear(72,64)
        self.out=nn.Sequential(nn.Linear(64,48),nn.SiLU(),nn.Linear(48,3))
        nn.init.zeros_(self.out[-1].weight)
        nn.init.zeros_(self.out[-1].bias)
    def forward(self,x,heading):
        u=self.embed(x)
        z=self.history(u)[0] if self.mode!='instant' else self.history(u)
        a=self.out(z).tanh()*x.new_tensor([24.,14.,.45])
        delta=torch.cat([rotate(a[...,:2],heading[:,None]),a[...,2:]],-1)
        return torch.cat([0*delta[:,:1],delta[:,1:]],1)

def predict(p,d,r,heading,net,gain=1.):
    return act(p,gain*net(features(p,d,r,heading),heading))
