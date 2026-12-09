import torch

def link_input(sensor):
    d, r = sensor['d'], sensor['r']
    seen = (r[..., 0] > 0).float()
    first = r[..., 0]
    h = torch.sqrt((first.square() - d.square()).clamp_min(0))/2
    gap = torch.where(r[..., 1] > 0, r[..., 1]-first, 0.)
    width = (r.amax(-1)-first).clamp_min(0)
    return torch.stack([d/12, seen, first/48, h/24, (r > 0).sum(-1)/3,
                        gap/10, width/20, (first-d)*seen/40], -1)

def features(x):
    # All temporal differences end at the current observation.
    diffs = [x]
    for k, scale in [(1, 10), (4, 5), (12, 2)]:
        lag = min(k, x.shape[1])
        prev = torch.cat([x[:, :1].expand(-1, lag, -1, -1), x[:, :-lag]], 1)
        valid = x[..., 1] * prev[..., 1]
        change = (x - prev)*scale
        diffs.append(torch.stack([change[..., 0], change[..., 1]/scale,
                                 change[..., 2]*valid, change[..., 3]*valid], -1))
    return torch.cat(diffs, -1).clamp(-5, 5)

def gru_seq(layer, x):
    b, t, n, _ = x.shape
    y, _ = layer(x.transpose(1, 2).reshape(b*n, t, -1))
    return y.view(b, n, t, -1).transpose(1, 2)

def stress_refine(q, d, strength=.2, steps=6):
    """Damped Gauss-Newton minimizing measured range SSE + strength * shape displacement SSE.
    The zero-mean prior comes from the measurement network only. Bounded storage per chunk.
    """
    n = q.shape[2]
    eye = torch.eye(2*n, device=q.device)
    i, j = torch.triu_indices(n, n, 1, device=q.device)
    edge = torch.eye(n, device=q.device)[i]-torch.eye(n, device=q.device)[j]
    batches=[]
    for current, lengths in zip(q.flatten(0,1).split(1024), d.flatten(0,1).split(1024)):
        p = current
        for _ in range(steps):
            delta = p[:,i]-p[:,j]
            pred = torch.linalg.vector_norm(delta, dim=-1)
            J = ((delta/pred.clamp_min(1e-5).unsqueeze(-1))[:,:,None,:]
                 *edge[None,:,:,None]).flatten(2)
            jt = J.transpose(1,2)
            r = (jt @ (pred-lengths).unsqueeze(-1)).squeeze(-1) + strength*(p-current).flatten(1)
            step = torch.linalg.solve_ex(jt @ J + (strength+1e-3)*eye, r.unsqueeze(-1))[0]
            p = p - step.view_as(p)
        batches.append(p-p.mean(1,True))
    return torch.cat(batches).view_as(q)
