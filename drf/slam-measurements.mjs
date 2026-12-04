import {createRng} from './rng.mjs';

// Simulator sensor boundary. V1's surveyed start is released once. Each optional
// one-way range z_ij = ||p_i-p_j|| + sigmaD*epsilon has independent noise.
// Input: current poses[V][2] in metres and unordered one-based pair IDs.
// Work O(V²) for all pairs. Only this frame is used.
export function measureSlamWire(wire, poses, {seed,sigmaD}, method) {
  const ranged = method === 'spline-slam-range';
  if (!ranged && (method !== 'spline-slam' || wire.t !== 1)) return wire;
  const result = {...wire};
  if (wire.t === 1) result.slamAnchorStart = poses[0].slice();
  if (ranged) result.slamDirectRanges = wire.configs.map(({i,j}) => {
    const a = poses[i - 1], b = poses[j - 1];
    const noise = createRng(seed, 'direct-range', wire.t, i, j).normal();
    return {i, j, dHat: Math.hypot(a[0]-b[0], a[1]-b[1]) + sigmaD*noise, sigmaD};
  });
  return result;
}

// Attach the selected sensors after reading physical paths from a cache or DGX.
export function withSlamMeasurements(scene, method) {
  if (method !== 'spline-slam' && method !== 'spline-slam-range') return scene;
  const wire = scene.wire.map((frame,k) => measureSlamWire(frame, scene.truth[k].p, scene.input, method));
  return {...scene, wire};
}
