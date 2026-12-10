"""Measurement-driven rigid corrections to the current Direct receiver.

Data p[B,T,N,2] in metres, d[B,T,N(N-1)/2], r[B,T,P,E] positive sorted
echo lengths (zero padding) and h[B] V1's initial heading in radians. Each
link contributes a temporal innovation and its measured geometry. Spatial
pooling is invariant to permutations of the vehicles other than anchored V1.
No calibrated speed, route class, forward sign or packet index is an input.
"""
import torch
from torch import nn
from torch.nn import functional as F

def lag(x,k):
    pad=x[:,:1].expand(-1,min(k,x.size(1)),*x.shape[2:])
    return torch.cat((pad,x[:,:-k]),1)

def rotate(v,a):
    x,y=v.unbind(-1)
    return torch.stack((a.cos()*x-a.sin()*y,a.sin()*x+a.cos()*y),-1)

def apply(p,shift):
    centre=p.mean(2,True)
    q=centre+rotate(p-centre,shift[...,2,None])+shift[...,None,:2]
    return torch.cat((p[:,:1],q[:,1:]),1)

def matched_delta(echo,earlier):
    """Symmetric nearest echo distances, downweight probable association swaps.
    Output signed path-length innovation, mean absolute residual and usable
    match fraction per link. Only the retained E<=6 observed echoes are used.
    """
    valid=(echo[...,None]>0)&(earlier.unsqueeze(-2)>0)
    change=echo[...,None]-earlier.unsqueeze(-2)
    costs=torch.where(valid,change.abs(),1e5)
    best_cur=change.gather(-1,costs.argmin(-1,True)).squeeze(-1)
    best_prev=change.gather(-2,costs.argmin(-2,True)).squeeze(-2)
    v=torch.cat([best_cur,best_prev],-1)
    mask=torch.cat([valid.any(-1),valid.any(-2)],-1)
    w=mask/(1+(v/3).square())
    return torch.stack([(v*w).sum(-1)/w.sum(-1).clamp_min(.05),
                        (v.abs()*w).sum(-1)/w.sum(-1).clamp_min(.05),
                         w.sum(-1)/mask.sum(-1).clamp_min(1)],-1)

def features(p,d,r,h):
    """O(B*T*P*E²) time and temporary space; 3 temporal baselines.
    Feature vector ends in the confidence and signed axes of the *estimated*
    fleet geometry in V1-heading coordinates. Repeated/missing echoes are valid.
    """
    centre=p.mean(2)
    local=rotate(p-centre[:,:,None],-h[:,None,None])
    centre=rotate(centre-centre[:,:1],-h[:,None])
    i,j=torch.triu_indices(p.size(2),p.size(2),1,device=p.device)
    chord=local[:,:,i]-local[:,:,j]
    midpoint=.5*(local[:,:,i]+local[:,:,j])
    unit=F.normalize(chord,dim=-1,eps=.2)
    ux,uy=unit.unbind(-1)
    lshape=(local.square()).mean(2)
    xx,yy=lshape.unbind(-1);xy=local.prod(-1).mean(2)
    sym=torch.stack((xx-yy,2*xy),-1)
    angle=.5*torch.atan2(sym[...,1],sym[...,0])
    direction=torch.stack([angle.cos(),angle.sin()],-1)
    direction=direction*torch.where((local[:,:,0]*direction).sum(-1,True)<0,-1.,1.)
    anis=sym.norm(dim=-1)/(xx+yy).clamp_min(.1)
    size=(xx+yy).sqrt().clamp_min(.5)
    mx,my=(midpoint/size[...,None,None]).unbind(-1)
    # Link grouping preserves along-formation and cross-formation differences.
    # The constant group keeps visibility when a sector has zero midpoint.
    groups=torch.stack([torch.ones_like(mx),torch.sigmoid(4*mx),torch.sigmoid(-4*mx),
        torch.sigmoid(4*my),torch.sigmoid(-4*my),(i==0).expand_as(mx).float(),
        ux.square(),uy.square(),(.5+ux*uy).clamp(0,1)],-1)
    w=groups/groups.sum(2,True).clamp_min(.02)
    def pool(q):
        return (w.transpose(-1,-2)@q).flatten(2)
    present=r>0
    card=present.sum(-1).float()
    high=torch.amax(r,dim=-1)
    low=r[...,0]
    spread=(d-d[:,:1]).square().mean(2).sqrt()
    initial=torch.stack([d/18,d-d[:,:1],low/35,(high-low)/15,card/3],-1)
    packed=[centre/30,local[:,:,0]/12,lshape.sqrt()/10,xy[...,None]/45,
            spread[...,None]/8,spread.cummax(1).values[...,None]/8,pool(initial)]
    for k in (1,4,12):
        scale=k**.5
        dd=d-lag(d,k)
        de=matched_delta(r,lag(r,k))
        rel=local-lag(local,k)
        delta_ij=rel[:,:,i]-rel[:,:,j]
        dv=(rel[:,:,i]+rel[:,:,j])/2
        radial=(unit*delta_ij).sum(-1)
        tangential=unit[...,0]*delta_ij[...,1]-unit[...,1]*delta_ij[...,0]
        motion=centre-lag(centre,k)
        links=torch.stack([dd/scale,dd.abs()/scale,(dd-radial)/scale,tangential/scale,
            dv[...,0]/scale,dv[...,1]/scale,de[...,0]/scale,de[...,1]/scale,de[...,2],
            (card-lag(card,k))/3],-1)
        packed.extend([motion/scale,rel.square().mean(2).sqrt()/scale,
                       (dv*de[...,:1]).mean(2)/k,pool(links)])
    return torch.cat([torch.asinh(torch.cat(packed,-1)),anis[...,None],direction],-1)

class ProposalFilter(nn.Module):
    """Instant local-frame regression, innovation-gated recurrence or mixture.
    forward returns [B,T,3] common (dx,dy,angle) in world axes. parts returns
    this estimate, candidate poses relative to p ([B,T,K,3]) and logits.
    """
    def __init__(self,dim,mode):
        super().__init__()
        self.mode=mode
        self.encode=nn.Sequential(nn.Linear(dim,80),nn.LayerNorm(80),nn.SiLU(),nn.Linear(80,64),nn.SiLU())
        self.history=nn.GRU(64,48,batch_first=True)
        self.fuse=nn.Sequential(nn.Linear(112,64),nn.SiLU())
        self.read=nn.Linear(64,3)
        nn.init.zeros_(self.read.weight);nn.init.zeros_(self.read.bias)
        self.propose=nn.Linear(64,9)
        self.rate=nn.Linear(64,6)
        self.register_buffer('calibration',torch.tensor([1.,1.,1.]))
    def parts(self,x,h):
        v=self.encode(x)
        hidden=self.history(v)[0]
        fused=self.fuse(torch.cat([v,hidden],-1))
        g=x[..., -2:]
        angle=torch.atan2(g[...,1],g[...,0])
        if self.mode=='instant': fused=v
        common=self.read(fused).tanh()*x.new_tensor([24.,11.,.55])
        raw=self.propose(fused).view(*fused.shape[:-1],3,3).tanh()
        scale=x.new_tensor([12.,7.,.28])
        local=raw*scale
        def world(a,direction):
            return torch.cat([rotate(a[...,:2],direction),a[...,2:]],-1)
        h0=h[:,None]
        c=world(common,h0)
        z=world(local,angle[...,None]+h0[...,None])
        zero=torch.zeros_like(c)
        # Three learned signed increments in an observed local fleet basis,
        # plus their weighted mean and an exact zero correction. No sign clip.
        candidates=torch.stack((zero,c,c+z[:,:,0],c+z[:,:,1],c+z[:,:,2],
                                world(common,angle+h0)),2)
        logits=self.rate(fused)
        if self.mode=='mixture':
            delta=(candidates*logits.softmax(2)[...,None]).sum(2)
        elif self.mode=='gated':
            w=logits[...,:3].softmax(2)
            delta=w[...,:1]*c+w[...,1:2]*candidates[:,:,-1]+w[...,2:3]*world(self.read(v).tanh()*scale,h0)
        elif self.mode=='instant':
            delta=world(common,angle+h0)
        else:delta=c
        centre,width,floor=self.calibration.unbind()
        reliability=floor+(1-floor)*torch.sigmoid((x[...,8].sinh()*8-centre)/width)
        first=lambda a:torch.cat((0*a[:,:1],a[:,1:]),1)
        return first(delta*reliability[...,None]),first(candidates*reliability[...,None,None]),logits
    def forward(self,x,h):
        return self.parts(x,h)[0]

def predict(p,d,r,h,net,gain=1):
    return apply(p,net(features(p,d,r,h),h)*gain)
