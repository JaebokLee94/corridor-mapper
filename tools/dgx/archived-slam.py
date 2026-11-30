"""Measured JSONL -> 2026-11-25 unknown-start SLAM -> terminal common-tangent wall.
Inputs u[T,V,2] (relative displacements in m), offset[T*L+1], echo[N] (m) and
optional direct[T,L] (m), where L=V*(V-1)/2. All arrays end at the current epoch.
Output contains inferred offsets q[V,2], the last poses u[-1]+q, and the upper
wall in metres on the archived x=0..100 m grid. Unavailable heights are null.
"""
import argparse
import json
import subprocess
import sys
from pathlib import Path

import numpy as np

GRID = np.arange(501) * .2
WORKER = Path(__file__).with_name('archived-slam-readout.mjs')


def unpack(packet):
    u = np.asarray(packet['u'], dtype=float)
    if u.ndim != 3 or u.shape[1:] not in ((3, 2), (10, 2)) or not len(u) or not np.isfinite(u).all():
        raise ValueError('u must have finite shape [T,3,2] or [T,10,2] with T >= 1')
    t, vehicles = u.shape[:2]
    links = vehicles * (vehicles - 1) // 2
    off = np.asarray(packet['offset'])
    echo = np.array(packet['echo'], dtype=float, copy=True)
    if (off.shape != (t * links + 1,) or off.dtype.kind not in 'iu' or off[0] != 0
            or (off[1:] < off[:-1]).any() or echo.ndim != 1 or off[-1] != len(echo)):
        raise ValueError('offset must be integer cumulative offsets indexing echo in frame, pair order')
    if not np.isfinite(echo).all() or (echo <= 0).any():
        raise ValueError('echo path lengths must be positive and finite')
    # The archived learned decoder uses the first return as the shortest path.
    for start, stop in zip(off[:-1], off[1:]):
        echo[start:stop].sort()
    direct = packet.get('direct')
    if direct is not None:
        direct = np.asarray(direct, dtype=float)
        if direct.shape != (t, links) or not np.isfinite(direct).all() or (direct <= 0).any():
            raise ValueError('direct, when provided, must give one finite positive range per frame and pair')
    return u, off, echo, direct


def heights(wall):
    return [float(y) if np.isfinite(y) else None for y in wall]


def estimate(packet, args, solvers, weights, backend):
    cp, build_solver, features, decode = backend
    u, off, echo, direct = unpack(packet)
    vehicles, case = u.shape[1], 3 if direct is None else 1
    physical = 'full' if args.arm == 'full' else 'pruned'
    if (vehicles, physical) not in solvers:
        solvers[vehicles, physical] = build_solver(vehicles, physical)
    state = solvers[vehicles, physical](u, off, echo, cp, direct)
    q = state['multi_starts'][-1]
    wall = state['multi_wall'][-1].copy()
    selected = int(state['selected'][-1])
    result = dict(frames=len(u), vehicles=vehicles, arm=args.arm,
                  sensor='echo-only' if direct is None else 'direct+echo',
                  x=GRID.tolist(), q=None, lastPoses=None, cudaCalls=0, updatedColumns=0,
                  wall=heights(wall), status='insufficient-observations')
    if selected < 0:
        return result
    result.update(q=q.tolist(), lastPoses=(u[-1] + q).tolist(), status='no-wall-support')
    if not np.isfinite(wall).any():
        return result
    if args.arm == 'learned':
        if not weights:
            with np.load(args.archive / 'model.npz', allow_pickle=False) as model:
                weights.update({k: cp.asarray(model[k]) for k in model})
        a = dict(u=u, offset=off, echo=echo)
        feat, anchor, _, _ = features(a, q, wall, case, cp)
        wall = cp.asnumpy(decode(feat, anchor, wall, vehicles, case, weights, cp, 'learned'))
    payload = dict(u=u.tolist(), offset=off.tolist(), echo=echo.tolist(), q=q.tolist())
    proc = subprocess.run([args.node, WORKER], input=json.dumps(payload, allow_nan=False),
                          text=True, capture_output=True)
    if proc.returncode:
        raise RuntimeError('Common tangent worker failed: ' + proc.stderr.strip())
    reply = json.loads(proc.stdout)
    updated = np.zeros_like(GRID, dtype=bool)
    for segment in reply['curves']:
        curve = np.asarray(segment)
        mask = (GRID >= curve[0, 0] - 1e-8) & (GRID <= curve[-1, 0] + 1e-8) & np.isfinite(wall)
        # Weight 1 at the intersection was frozen on eight tuning formations in all 12 groups.
        wall[mask] = np.interp(GRID[mask], curve[:, 0], curve[:, 1])
        updated |= mask
    result.update(wall=heights(wall), updatedColumns=int(updated.sum()),
                  cudaCalls=reply['cudaCalls'], status='estimated')
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--archive', type=Path, required=True, help='Private new-slam source directory from 2026-11-25')
    parser.add_argument('--arm', choices=('full', 'pruned', 'learned'), default='pruned')
    parser.add_argument('--node', default='node', help='Node executable matching stationary.node')
    args = parser.parse_args()
    args.archive = args.archive.resolve()
    if not (args.archive / 'core.py').is_file():
        parser.error('--archive must contain the original core.py; preserve its sibling solver dependencies')
    sys.path.insert(0, str(args.archive))
    import cupy as cp
    from core import solver
    from readout import features, decode
    device = cp.cuda.runtime.getDeviceProperties(0)['name'].decode()
    if 'H200' not in device:
        parser.error('The tested research backend requires an allocated H200')
    solvers, weights = {}, {}
    for number, line in enumerate(sys.stdin, 1):
        if not line.strip():
            continue
        try:
            result = estimate(json.loads(line), args, solvers, weights, (cp, solver, features, decode))
            print(json.dumps(result, allow_nan=False, separators=(',', ':')), flush=True)
        except (KeyError, TypeError, ValueError, RuntimeError) as error:
            raise SystemExit(f'Input line {number}: {error}') from error


if __name__ == '__main__':
    main()
