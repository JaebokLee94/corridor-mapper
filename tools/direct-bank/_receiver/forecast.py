"""Direct-Predict, two frozen raters of the same 15 pose hypotheses.

Float32 metres and radians. Each of 15 pose histories has a private map of
oriented patches. Predict packet t from history through t-1, then score it
with packet t. The shared GRU never revises previously reported poses.
"""
import torch
from torch import nn
from torch.nn import functional as F

from . import load_weights, pick
from .bank import rotate
from .beam import before
from .hybrid import get_model


def _hypotheses(p):
    """H33 [B,T,N,2] -> symmetric centre and yaw corrections [B,T,15,3]."""
    centre = p.mean(2)
    x, y = (centre - centre[:, :1]).unbind(-1)
    recent = centre - before(centre, 7)
    change = (centre - before(centre, 5)) - (before(centre, 5) - before(centre, 10))
    zero = torch.zeros_like(x)
    width = torch.tanh((x.square() + y.square()).sqrt() / 9)
    # The order matches the trained bank, including its zero correction.
    options = [
        (.115 * x, zero, zero),
        (zero, .38 * y, zero),
        (zero, zero, .21 * width),
        (.38 * recent[..., 0], .32 * recent[..., 1], zero),
        (zero, zero, .14 * torch.tanh(recent[..., 0] / 4)),
        (.115 * x * 1.9, zero, zero),
        (.62 * change[..., 0], .62 * change[..., 1], zero),
    ]
    offsets = [torch.stack((zero, zero, zero), -1)]
    for option in options:
        delta = torch.stack(option, -1)
        offsets.extend((-delta, delta))
    return torch.stack(offsets, 2)


def _act(p, z):
    centre = p.mean(-2, keepdim=True)
    yaw = z[..., 2:3]
    return centre + rotate(p - centre, yaw.cos(), yaw.sin()) + z[..., None, :2]


def _contacts(p, r, z):
    """Retain one patch per distinct link, up to four per time step."""
    xy, weight = pick.propose(p, r)
    mass, rank = weight[..., 0].max(3)
    links = mass.argsort(dim=2, descending=True, stable=True)[:, :, :4]
    idx = links * r.size(3) + rank.gather(2, links)
    i, j = torch.triu_indices(p.size(2), p.size(2), 1, device=p.device)

    def gather(points, ids):
        return points.gather(2, ids[..., None].expand(-1, -1, -1, 2))

    q = gather(xy[..., 0, :].flatten(2, 3), idx)
    u, v = gather(p, i[links]), gather(p, j[links])
    normal = F.normalize(F.normalize(q - u, dim=-1) + F.normalize(q - v, dim=-1), dim=-1)
    centre = p.mean(2)[:, :, None, None]
    yaw = z[..., 2:3]
    cos, sin = yaw.cos(), yaw.sin()
    location = centre + rotate(q[:, :, None] - centre, cos, sin) + z[..., None, :2]
    return location, rotate(normal[:, :, None], cos, sin), mass.gather(2, links)[:, :, None]


def _forecast(p, r, z):
    """Build the states for the next packet using only prior observed ranges."""
    q, normal, mass = _contacts(p, r, z)
    poses = _act(p[:, :, None], z)
    basis = []
    for k in (1, 2, 4, 8, 12):
        delta = (poses - before(poses, k)) / k
        basis.extend((delta, delta / (1 + delta.square().sum(-1, True)).sqrt()))
    coef = load_weights('models/filter.pt').to(p.device)
    next_pose = poses + torch.stack(basis, -1) @ coef
    lags = (1, 3, 6, 11, 19)

    def memory(x):
        return torch.cat([before(x, k) for k in lags], 3)

    loc, n = memory(q), memory(normal)
    age = p.new_tensor(lags).repeat_interleave(q.size(3))
    valid = torch.arange(p.size(1), device=p.device)[None, :, None, None] >= age
    # Evidence from another scan raises a patch's support before scoring.
    du = loc.unsqueeze(-2) - q.unsqueeze(-3)
    alignment = (n.unsqueeze(-2) * normal.unsqueeze(-3)).sum(-1).clamp(-1, 1)
    error = (du * n.unsqueeze(-2)).sum(-1)
    affinity = torch.exp(-du.square().sum(-1) / 75 - 7 * (1 - alignment))
    support = (affinity / (1 + error.square()) * mass.unsqueeze(-2)).amax(-1)
    return next_pose, loc, n, memory(mass) * valid, support


def _reflect(next_pose, loc, n, mass, support):
    """Mirror a focus across the patch tangent and allow the footpoint to slide."""
    i, j = torch.triu_indices(next_pose.size(3), next_pose.size(3), 1, device=loc.device)
    a = next_pose[:, :, :, i, None, :] - loc.unsqueeze(3)
    b = next_pose[:, :, :, j, None, :] - loc.unsqueeze(3)
    n = n.unsqueeze(3)
    hu, hv = -(a * n).sum(-1), -(b * n).sum(-1)
    tau = hu / (hu + hv).clamp_min(.05)

    def tangent(x):
        return x[..., 0] * n[..., 1] - x[..., 1] * n[..., 0]

    d, e = tangent(a), tangent(b)
    pred = torch.hypot(hu + hv, d - e)
    slide = d + tau * (e - d)
    fixed = a.norm(dim=-1) + b.norm(dim=-1)
    ok = (hu > .05) & (hv > .05)
    gate = mass.unsqueeze(3) * ok * torch.exp(-.5 * (slide / 4.5).square())
    return pred, fixed, gate, gate * (.15 + .85 * support.unsqueeze(3)), slide


def _scores(frozen, ranges):
    """Compute 14 per-branch features on identical observed vehicle pairs."""
    pred, fixed, gate, support, slide = frozen
    obs = ranges[:, :, None, :, :, None]
    valid = (obs > 0).float()
    known = (support.sum(-1).amin(2, True) > .015).float()

    def avg(x):
        return (x * valid.squeeze(-1)).sum(-1) / valid.sum((-1, -2)).clamp_min(1)

    def norm(w):
        return w / w.sum(-1, True).clamp_min(1e-12)

    def chamfer(residual):
        cost = (residual / 2.4).square().clamp_max(1)
        back = (cost * valid + 1 - valid).amin(-2)
        fwd = cost.masked_fill(gate.unsqueeze(-2) < .025, 1).amin(-1)
        return avg(fwd) + (norm(gate) * back).sum(-1)

    distances = (pred.unsqueeze(-2) - obs).abs()
    ch = chamfer(distances)
    fixed_cost = chamfer((fixed.unsqueeze(-2) - obs).abs())
    sd = (.73 + .023 * slide.square().clamp_max(64)).unsqueeze(-2)
    err = distances / sd
    tail = (pred.unsqueeze(-2) + obs) / sd
    # Fold both densities onto nonnegative ranges, including unmatched echoes.
    density = (2 / (3**.5 * torch.pi)) / sd * (
        (1 + err.square() / 3).pow(-2) + (1 + tail.square() / 3).pow(-2))

    def cost(den, w):
        hit = .90 * w.sum(-1, True) / (w.sum(-1, True) + .08)
        background = torch.exp(-obs.squeeze(-1) / 65) / 65
        prob = (den * norm(w).unsqueeze(-2)).sum(-1)
        return -avg(((1 - hit) * background + hit * prob).clamp_min(1e-30).log())

    student = cost(density, gate)
    supported = cost(density, support)
    gaussian = cost((torch.exp(-.5 * err.square()) + torch.exp(-.5 * tail.square()))
                    / ((2 * torch.pi)**.5 * sd), support)
    # Penalize multiple measurements claiming the same predicted component.
    prob = density * norm(support).unsqueeze(-2) * valid
    post = prob / (prob.sum(-1, True) + .004)
    post = post / post.sum(-2, True).clamp_min(1)
    hit = post.sum(-1)
    reverse = (norm(support) * (1 - post.sum(-2))).sum(-1)
    excl = avg(1 - hit) + reverse
    common = support.mean(2, True)
    spread = (norm(common) * pred.var(2, unbiased=False, keepdim=True)).sum(-1)
    info = (spread >= .16).float() * known
    mass = support.sum(-1).clamp_max(1)
    features = [known * fixed_cost, known * ch, gaussian, student, supported,
                known * excl, info * supported, info * excl, info * ch, mass,
                avg(hit), known * reverse, avg((post * err.clamp_max(5)).sum(-1)),
                info.expand_as(mass)]
    return torch.stack([x.mean(-1) for x in features], -1)


class Rater(nn.Module):
    def __init__(self):
        super().__init__()
        self.embed = nn.Sequential(nn.Linear(37, 32), nn.SiLU(), nn.Linear(32, 20), nn.SiLU())
        self.hist = nn.GRU(20, 24, batch_first=True)
        self.read = nn.Linear(24, 1)

    def forward(self, f, z):
        b, t, k, _ = f.shape
        d = f - f.mean(2, True)
        a = z / z.new_tensor([5., 3., .15])
        meta = torch.cat([a, a.abs(), a - before(a, 4)], -1)
        x = torch.cat([f, torch.asinh(d * 12), meta], -1)
        y = self.embed(x).transpose(1, 2).reshape(b * k, t, 20)
        return self.read(self.hist(y)[0]).view(b, k, t).transpose(1, 2)


def correct_poses(p, r, d):
    """Poses [B,T,N,2], echoes [B,T,P,6], direct [B,T,P] -> poses [B,T,N,2].

    O(B*T*15*P*J*6) after contact extraction, J <= 20 past patches.
    Block the large echo-patch product over time, keeping the full GRU history.
    """
    if p.size(1) == 1:
        return p
    z = _hypotheses(p)
    prior = _forecast(p[:, :-1], r[:, :-1], z[:, :-1])
    chunks = []
    for start in range(0, p.size(1) - 1, 8):
        frozen = _reflect(*(x[:, start:start + 8] for x in prior))
        chunks.append(_scores(frozen, r[:, start + 1:start + 9]))
    features = F.pad(torch.cat(chunks, 1), (0, 0, 0, 0, 1, 0))
    def average(name):
        logits = get_model(Rater, name)(features, z)
        return (logits.softmax(2)[..., None] * z).sum(2)

    # The running peak of RMS changes in direct distances is invariant to
    # rigid motion and relabelling. Centre = fit p90 in metres, width = p90/4.
    # No future maximum, trajectory class, known layout or speed setting.
    peak = (d - d[:, :1]).square().mean(-1).sqrt().cummax(1).values
    centre = 11.754579544067383
    w = torch.sigmoid((peak - centre) / (centre / 4))[..., None]
    offset = w * average('rater-lane') + (1 - w) * (.5 * average('rater-both'))
    result = _act(p, offset)
    result[:, 0] = p[:, 0]
    return result
