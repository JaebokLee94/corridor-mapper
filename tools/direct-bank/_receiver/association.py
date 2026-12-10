"""One-step range evidence for uncertain mirror planes. All coordinates are metres.

features(p[B,T,N,2], r[B,T,P,6], z[B,T,K,3]) -> [B,T,K,12], float32.
The map and predicted measurement at t depend on data through t-1. A row at t
is updated once with r[t]. Joint matching permits different links to reflect
from the same uncertain wall, with one-to-one matching within each link.
No ground truth, route, velocity setting or clock enters the estimator.
"""
import math
import torch
from torch.nn import functional as F

if __package__:
    from . import forecast as previous
else:
    from _receiver import forecast as previous

NAMES = ('fixed_nll', 'uncertain_nll', 'cross_link_nll', 'match_fraction',
         'ambiguous_mass', 'signed_innovation', 'missed_mass', 'uncertainty',
         'local_support', 'dx', 'dy', 'yaw')


def plane_variance(q, normal, mass):
    """Estimate Var(offset [m]), Var(normal angle [rad]) from nearby patches.

    Local residuals include curvature and inferred contact error. Offset and
    angle priors have two effective samples and remain broad at low support.
    """
    dq = q.unsqueeze(-2) - q.unsqueeze(-3)
    cosine = (normal.unsqueeze(-2) * normal.unsqueeze(-3)).sum(-1).clamp(-1, 1)
    offset = (dq * normal.unsqueeze(-2)).sum(-1)
    near = torch.exp(-dq.square().sum(-1) / 100 - 6 * (1 - cosine))
    other = 1 - torch.eye(q.size(-2), device=q.device, dtype=q.dtype)
    w = near * mass.unsqueeze(-2) * other
    count = w.sum(-1)
    offset_var = ((2 * 1.4 ** 2 + (w * offset.square().clamp_max(25)).sum(-1)) /
                  (2 + count))
    angle_var = ((2 * .16 ** 2 + (w * (1 - cosine.square())).sum(-1)) /
                 (2 + count))
    return offset_var, angle_var, count


def geometry(poses, q, normal):
    """Specular length and its Jacobian for a translating / turning formation.

    For wall-normal separations u and v, L²=||a-b||²+4uv. Plane perturbations
    give dL/dh=2(u+v)/L, dL/dangle=-2(v*a_t+u*b_t)/L.
    """
    i, j = torch.triu_indices(poses.size(3), poses.size(3), 1, device=q.device)
    a, b = poses[:, :, :, i, None], poses[:, :, :, j, None]
    n = normal.unsqueeze(3)
    tangent = torch.stack((-n[..., 1], n[..., 0]), -1)
    qa, qb = a - q.unsqueeze(3), b - q.unsqueeze(3)
    u, v = -(qa * n).sum(-1), -(qb * n).sum(-1)
    at, bt = (qa * tangent).sum(-1), (qb * tangent).sum(-1)
    length = ((at - bt).square() + (u + v).square()).clamp_min(1e-8).sqrt()
    shift = 2 * (u + v) / length
    tilt = -2 * (v * at + u * bt) / length
    slide = (v * at + u * bt) / (u + v).clamp_min(.05)
    valid = (u > .05) & (v > .05)
    centre = poses.mean(3, True).unsqueeze(4)
    def perpendicular(x):
        return torch.stack((-x[..., 1], x[..., 0]), -1)
    da = a - b - 2 * v[..., None] * n
    db = b - a - 2 * u[..., None] * n
    yaw = ((da * perpendicular(a - centre) + db * perpendicular(b - centre)).sum(-1) /
           length).clamp(-150, 150)
    jac = torch.cat((-shift[..., None] * n, yaw[..., None]), -1)
    return length, shift, tilt, slide, valid, jac


def belief(odds, iterations=3):
    """Loopy BP on a bipartite match graph, null assignments have weight 1.

    mu_ij = odds_ij/(1 + sum(l!=j) odds_il*nu_il), then nu_ij =
    1/(1+sum(k!=i) mu_kj). Reuse of one patch by distinct links is allowed.
    """
    nu = 1
    for _ in range(iterations):
        term = odds * nu
        mu = odds / (1 + (term.sum(-1, True) - term).clamp_min(0))
        nu = 1 / (1 + (mu.sum(-2, True) - mu).clamp_min(0))
    term = odds * nu
    return term / (1 + term.sum(-1, True))


def observe(poses, patchmap, ranges):
    """Score a chunk [B,Q,K] using r[B,Q,P,E] once, O(BQKPEJ), J<=20.

    Cross-link scores are conditional pseudolikelihoods. A plane's support
    for link p is updated from the current scan on links other than p.
    """
    q, normal, mass, support = patchmap
    var_h, var_angle, count = plane_variance(q, normal, mass)
    length, dh, da, slide, possible, jac = geometry(poses, q, normal)
    geom = possible * torch.exp(-.5 * (slide / 6).square())
    w = geom * mass.unsqueeze(3) * (.25 + .75 * support.unsqueeze(3))
    obs = ranges[:, :, None, :, :, None]
    live = obs > 0
    residual = obs - length.unsqueeze(-2)
    variance = (.4 ** 2 + .2 ** 2 + dh.square() * var_h.unsqueeze(3)
                + da.square() * var_angle.unsqueeze(3)).clamp(.16, 24 ** 2)
    def density(sd):
        scale = sd.unsqueeze(-2)
        # Fold across 0 so the likelihood integrates to unity on positive ranges.
        density0 = torch.exp(-.5 * (residual / scale).square())
        density1 = torch.exp(-.5 * ((obs + length.unsqueeze(-2)) / scale).square())
        return (density0 + density1) / (math.sqrt(2 * math.pi) * scale)
    den = density(variance.sqrt())
    bg = torch.exp(-obs / 65) / 65
    ratio = (den / bg.clamp_min(1e-12)).clamp_max(1e4)
    # If a patch is detected, at most one reported echo on this link is its
    # return. Average over possible echo identities under a clutter model.
    evidence = (ratio * live).sum(-2) / live.sum(-2).clamp_min(1)
    pd = .65 * geom
    message = (1 - pd + pd * evidence).clamp_min(1e-8).log().clamp(-2, 3)
    other = message.sum(3, True) - message
    rel = (geom.sum(3, True) - geom).clamp_min(1).sqrt()
    odds = mass.unsqueeze(3).clamp(.01, .95)
    exists = torch.sigmoid(torch.logit(odds) + other / rel)
    weight = w * exists
    observed = live.squeeze(-1)
    nobs = observed.sum((-2, -1)).clamp_min(1)
    def avg(x):
        return (x * observed).sum((-2, -1)) / nobs
    def nll(d, wt):
        total = wt.sum(-1, True)
        hit = .90 * total / (total + .12)
        mixture = (wt.unsqueeze(-2) * d).sum(-1) / total.clamp_min(1e-12)
        return -avg(((1 - hit) * bg.squeeze(-1) + hit * mixture).clamp_min(1e-12).log())
    def pair(v):
        return v / (v.sum(-1, True) + .12)
    post = belief(3 * ratio * pair(weight).unsqueeze(-2) * live)
    assigned = post.sum(-1)
    inv_var = post / variance.unsqueeze(-2)
    info = inv_var.sum(-2)
    innovation = (inv_var * residual).sum(-2)
    # Normal equations in [dx,dy,0.1*yaw_unit], with a soft zero-update
    # regularizer. Unobservable tangential translation receives zero update.
    scaled = jac * jac.new_tensor([1., 1., .1])
    design = scaled.flatten(3, 4)
    hess = design.transpose(-1, -2) @ (info.flatten(3, 4)[..., None] * design)
    rhs = design.transpose(-1, -2) @ innovation.flatten(3, 4)[..., None]
    shift = torch.linalg.solve(hess + torch.eye(3, device=q.device), rhs).squeeze(-1)
    check = [nll(density(torch.full_like(length, .7)), w), nll(den, w), nll(den, weight),
             avg(assigned), avg(assigned - post.amax(-1)),
             avg((post * (residual / variance.sqrt().unsqueeze(-2)).clamp(-6, 6)).sum(-1)),
             ((1 - post.sum(-2).clamp_max(1)) * pair(weight)).sum(-1).mean(-1),
             (pair(w) * variance.sqrt()).sum(-1).mean(-1),
             (pair(w) * count.unsqueeze(3)).sum(-1).mean(-1)]
    return torch.cat((torch.stack(check, -1), shift * shift.new_tensor([1., 1., .1])), -1)


def features(p, ranges, offsets):
    """Get comparable prequential features for the same P links for all K."""
    if p.size(1) == 1:
        return offsets.new_zeros(*offsets.shape[:-1], len(NAMES))
    predicted = previous._forecast(p[:, :-1], ranges[:, :-1], offsets[:, :-1])
    size = max(1, min(16, 512 // (p.size(0) * offsets.size(2))))
    chunks = []
    for start in range(0, p.size(1) - 1, size):
        poses, *patchmap = [x[:, start:start + size] for x in predicted]
        chunks.append(observe(poses, patchmap, ranges[:, start + 1:start + size + 1]))
    return F.pad(torch.cat(chunks, 1), (0, 0, 0, 0, 1, 0))


def branches(p):
    # Symmetric alternatives from the measured pose track, in metres/radians.
    return previous._hypotheses(p)[:, :, :9]
