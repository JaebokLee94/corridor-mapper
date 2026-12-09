import torch
from torch import nn
from .net import features, gru_seq

def measured_nodes(x,n):
    # A locally planar reflector gives h_i*h_j=(r_ij^2-d_ij^2)/4.
    # Relative log-heights come from the signless graph incidence system.
    i,j=torch.triu_indices(n,n,1,device=x.device)
    eye=torch.eye(n,device=x.device)
    incidence=eye[i]+eye[j]
    d=x[...,0]*12
    h=x[...,3]*24
    observed=(h>.25).float()
    a=observed[...,None]*incidence
    m=a.transpose(-1,-2) @ incidence
    mu=(observed*h).sum(-1,True)/observed.sum(-1,True).clamp_min(1)
    log_ratio=((h+.1)/(mu+.1)).log().clamp(-2,2)*observed
    rhs=2*log_ratio@incidence
    dh=torch.linalg.solve_ex(m+.03*eye,rhs.unsqueeze(-1))[0].squeeze(-1)
    height=mu*dh.clamp(-1,1).exp()
    # Centered squared distance matrix: diag(-J D^2 J/2).
    dd=d.square()@incidence/n
    radius=(dd-.5*dd.mean(-1,True)).clamp_min(0).sqrt()
    def avg(k):
        return k@incidence/(n-1)
    y=height.mean(-1,True)-height
    local=torch.stack([height/25,y/8,radius/9,avg(d)/10,avg(observed),
                       avg(h)/25,avg(x[...,4]),avg(x[...,5]),
                       (radius.square()-y.square()).clamp_min(0).sqrt()/8],-1)
    return local.clamp(-5,5)

class Graph(nn.Module):
    """Directed pair messages share parameters. Pooling is invariant to relabeling.
    q is the centered formation [B,T,N,2], c the translation relative to initial V1.
    """
    def __init__(self):
        super().__init__()
        self.chirality=nn.Linear(96,1)
        self.links=nn.GRU(20,32,batch_first=True)
        self.node=nn.GRU(9,32,batch_first=True)
        self.message=nn.Sequential(nn.Linear(32*3+9*2+20,64),nn.SiLU(),nn.Linear(64,48))
        self.history=nn.GRU(48+32+9+2,80,batch_first=True)
        self.fleet=nn.GRU(80*3+2,96,batch_first=True)
        self.xyz=nn.Sequential(nn.Linear(176,96),nn.SiLU(),nn.Linear(96,2))
        self.move=nn.Sequential(nn.Linear(96,64),nn.SiLU(),nn.Linear(64,4))

    def forward(self,x,g,bearing):
        b,t,n,_=g.shape
        tri=torch.triu_indices(n,n,1,device=x.device)
        i,j=tri
        u=features(x)
        z=torch.cat([gru_seq(self.links,u),u],-1)
        v=torch.cat([gru_seq(self.node,g),g],-1)
        # Simultaneous messages in both directions, same pair embedding.
        left=torch.cat([i,j])
        right=torch.cat([j,i])
        msg=self.message(torch.cat([v[:,:,left],v[:,:,right],torch.cat([z,z],2)],-1))
        pooled=(msg.transpose(-1,-2)@torch.eye(n,device=x.device)[left]).transpose(-1,-2)/(n-1)
        # Frozen initial survey, represented in the local mirror frame.
        # Bearing is [B,2] or the zero vector when withheld. No origin enters the GRUs.
        a=bearing[:,None,None].expand(-1,t,n,-1)
        f=gru_seq(self.history,torch.cat([pooled,v,a],-1))
        scene,_=self.fleet(torch.cat([f.mean(2),f.amax(2),f[:,:,0],a[:,:,0]],-1))
        q=self.xyz(torch.cat([f,scene.unsqueeze(2).expand(-1,-1,n,-1)],-1))*8
        q=q-q.mean(2,True)
        w=self.move(scene)
        # Both signs are allowed at every step, including after an initial turn.
        dx=w[...,0].cumsum(1)
        delta=torch.stack([dx-dx[:,:1],6*(w[...,1]-w[:,:1,1])],-1)
        # Refine the original anchor-to-centroid transform using the available prefix.
        offset=w[...,2:]*5
        c=delta+offset
        c=torch.cat([-q[:,0:1,0],c[:,1:]],1)
        return q,c,delta,offset,self.chirality(scene)

def observations(sensor,extra,n):
    from .net import link_input
    x=link_input(sensor)
    x[...,4]=extra['count']/3
    x[...,6]=(extra['max']-sensor['r'][...,0]).clamp_min(0)/20
    return x,measured_nodes(x,n)

def initial_frame(theta):
    # The global-to-local transform is a reflection if V1 initially points left.
    # It is its own inverse. It does not constrain any other heading or position.
    h=torch.stack((theta.cos(),theta.sin()),-1)
    side=h[:,0].sign()
    return torch.stack((h[:,0].abs(),h[:,1]),-1),side
