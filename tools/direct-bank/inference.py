"""Direct H33 receiver. One CPU thread, float32 metres, heading in radians.
One batch contains a single prefix with 1 <= T <= 100, N in {3,10},
P = N(N-1)/2 unordered vehicle pairs in lexicographic order (i<j).
Only the current wall is returned. Poses use no later measurements.
"""
import math
import torch

if __package__:
    from ._receiver import DEVICE, LOCK, bank, choose, expert, mixtures, wallx_pick
    from ._receiver.forecast import correct_poses
    from ._receiver.update import adjust
    from ._receiver import prop_update, prop_guard, robust_pose, att_joint, motion_head
else:
    from _receiver import DEVICE, LOCK, bank, choose, expert, mixtures, wallx_pick
    from _receiver.forecast import correct_poses
    from _receiver.update import adjust
    from _receiver import prop_update, prop_guard, robust_pose, att_joint, motion_head

torch.set_num_threads(1)


def _numbers(values, size, positive=False):
    if not isinstance(values, list) or len(values) != size:
        raise ValueError('Invalid measurement dimensions')
    if any(type(v) not in (int, float) or not math.isfinite(v) or abs(v) > 1e6
           or (positive and v <= 0) for v in values):
        raise ValueError('Invalid measurement value')
    return values


def _pack(payload):
    """Keep the six shortest positive echoes and full cardinality and maximum."""
    if not isinstance(payload, dict) or set(payload) != {'n', 'anchor', 'heading', 'd', 'r'}:
        raise ValueError('Expected only n, anchor, heading, d and r')
    n, d, r = payload['n'], payload['d'], payload['r']
    if type(n) is not int or n not in (3, 10):
        raise ValueError('Expected 3 or 10 vehicles')
    if not isinstance(d, list) or not 1 <= len(d) <= 100 or not isinstance(r, list) or len(d) != len(r):
        raise ValueError('Expected 1 to 100 matched packets')
    pairs = n * (n - 1) // 2
    anchor = _numbers(payload['anchor'], 2)
    heading = _numbers([payload['heading']], 1)
    echoes, counts, maxima = [], [], []
    for direct, frame in zip(d, r):
        _numbers(direct, pairs)
        if not isinstance(frame, list) or len(frame) != pairs:
            raise ValueError('Expected one echo list per vehicle pair')
        for paths in frame:
            if not isinstance(paths, list):
                raise ValueError('Expected a list of echo distances')
            values = sorted(_numbers(paths, len(paths), positive=True))
            echoes.append((values[:6] + [0.] * 6)[:6])
            counts.append(len(values))
            maxima.append(values[-1] if values else 0.)
    def tensor(x):
        return torch.tensor(x, dtype=torch.float32, device=DEVICE)
    shape = (1, len(d), pairs)
    s = dict(anchor=tensor([anchor]), d=tensor([d]), r=tensor(echoes).reshape(*shape, 6))
    e = dict(count=tensor(counts).reshape(shape), max=tensor(maxima).reshape(shape))
    return s, e, tensor(heading), n


@torch.inference_mode()
def predict(payload, *, forecast=False):
    """Return causal [T,N,2] positions and a [501,2] wall with unsupported entries null.
    Poses use causal GRUs and a T-by-T triangular solve. The wall uses 501 columns,
    97 sites per observed echo, and 4-frame inference blocks to limit CPU memory.
    """
    s, e, h, n = _pack(payload)
    v = expert.encode(s, e, h, n, expert.models())
    p = mixtures.estimate(v, s, e, h, LOCK['prior/freeze.json'])
    p = choose.estimate(p, s, e, h, LOCK['se2lock.json'])
    names, gain, first = LOCK['freeze.json']
    p, _, _ = bank.estimate(p, s, e, h, (['bank' + x for x in names], 'map', gain, first))
    if forecast:
        p = correct_poses(p, s['r'], s['d'])
        before = adjust(p, s['r'], s['d'], h)
        settings = LOCK['formation_proposals']
        initial, p = robust_pose.apply(before, s['d'], s['r'], h, settings['pose'], settings['gate'])
        published = p
        measurement = LOCK['measurement_update']
        p = att_joint.pose(published, s['d'], s['r'], h, measurement)
    if forecast:
        base_wall = att_joint.mapped(initial if settings['origin']=='initial' else before, published, p, s['r'], settings['warp'], measurement)
        wall = att_joint.postwall(p, s['r'], base_wall, measurement['wall'])[0]
        p = motion_head.apply(p, s['d'], s['r'], h, LOCK['formation_motion'])
    else:
        wall = wallx_pick.map(p, s['r'])[0]
    if not torch.equal(p[:, 0, 0], s['anchor']) or not p.isfinite().all():
        raise ArithmeticError('Invalid Direct pose')
    supported = wall.isfinite().all(-1).tolist()
    result = dict(positions=p[0].tolist(),
                  wall=[q if ok else None for q, ok in zip(wall.tolist(), supported)])
    if forecast:
        result['model'] = 'Direct-Predict'
        result['revision'] = 'facet-dwell-6'
    return result
