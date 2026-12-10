"""Learn a bounded centre-and-yaw correction from conditional range evidence.
Three score masks compare deterministic planes, uncertain planes and link BP.
The context-only arm masks all predictive evidence. We train the same recurrent
architecture and initialization for every mask. Float32, causal, metres/radians.
"""
import torch
from torch import nn
if __package__:
    from .association import branches, features, previous
else:
    from association import branches, features, previous

MODES = ('context','fixed','uncertain','joint')


def inputs(p, d, f):
    centre = p.mean(2)
    delta = centre - centre[:, :1]
    before = previous.before
    std = lambda v: v.std(-1, unbiased=False)
    span = (d - d[:, :1]).square().mean(-1).sqrt()
    pieces = [delta / 24, (p - centre[:, :, None]).square().mean(2).sqrt() / 8,
              d.mean(-1, True) / 20, std(d)[..., None] / 10,
              span[..., None] / 8, span.cummax(1).values[..., None] / 8]
    for k in (1,4,12):
        diff = d - before(d,k)
        pieces.extend([(centre - before(centre,k)) / (k**.5),
                       diff.mean(-1,True) / (k**.5), std(diff)[...,None] / (k**.5)])
    ctx = torch.asinh(torch.cat(pieces,-1))
    scale = f.new_tensor([4.,4.,4.,1.,1.,1.,1.,3.,3.,2.,2.,.1])
    a = torch.asinh(f / scale)
    diff = torch.asinh((f - f[:,:,:1]) / scale * 8)
    # Fixed branch identity encodes only the ordered signed alternatives.
    return torch.cat([ctx, a[:,:,0], diff.flatten(2)],-1)


class Correction(nn.Module):
    def __init__(self):
        super().__init__()
        self.enc = nn.Sequential(nn.Linear(140,48), nn.SiLU())
        self.gru = nn.GRU(48,48,batch_first=True)
        self.read = nn.Linear(48,3)
        nn.init.zeros_(self.read.weight)
        nn.init.zeros_(self.read.bias)

    def forward(self, x, mode):
        # 20 direct-range/pose features; 12 absolute and 9*12 relative scores.
        mask = x.new_zeros(12)
        if mode == 'fixed':
            mask[0] = 1
        elif mode == 'uncertain':
            mask[[0,1,7,8]] = 1
        elif mode == 'joint':
            mask[:] = 1
        elif mode != 'context':
            raise ValueError('Unknown score group')
        encoded = torch.cat([x[:,:,:20], x[:,:,20:] * mask.repeat(10)],-1)
        raw = self.read(self.gru(self.enc(encoded))[0])
        offset = torch.tanh(raw) * x.new_tensor([16.,10.,.5])
        return torch.cat([offset[:,:1] * 0, offset[:,1:]],1)


def correction(p,d,r,net,mode,gain=1):
    """Deployment call. Arrays match the sensor packet, d has all direct links."""
    f = features(p, r, branches(p))
    return net(inputs(p,d,f), mode) * gain


def apply(p, delta):
    out = previous._act(p,delta)
    return torch.cat([p[:,:1],out[:,1:]],1)
