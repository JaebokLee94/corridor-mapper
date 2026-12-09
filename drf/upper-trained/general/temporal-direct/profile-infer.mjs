import weights from './profile-weights.mjs?v=20261209-joint-direct';
import { profileFeatures } from './profile.mjs?v=20261209-joint-direct';
// Three zero-padded spatial convolutions, no mixing between snapshots.
export function displacements(features) {
  let input = features;
  for (const layer of [0, 3, 5]) {
    const kernel = weights[layer + '.weight'],
      bias = weights[layer + '.bias'];
    input = input.map((_, x) =>
      kernel.map((filters, i) => {
        let v = bias[i];
        for (let d = -2; d <= 2; d++) {
          const r = input[x + d];
          if (r) for (let j = 0; j < r.length; j++) v += r[j] * filters[j][d + 2];
        }
        return layer === 5 ? v : v / (1 + Math.exp(-v));
      }),
    );
  }
  return input.map((a) => Math.min(5, Math.max(-5, a[0])));
}
export function translate(lines, delta, gain) {
  return lines.map((line) =>
    line.map(([x, y]) => {
      const u = Math.max(0, Math.min(100, x)),
        k = Math.min(99, Math.floor(u));
      return [x, y + gain * (delta[k] + (u - k) * (delta[k + 1] - delta[k]))];
    }),
  );
}
export function refineMap(evidence, map, n, route, gain) {
  const d = displacements(profileFeatures(evidence.read(map.curves), n, route));
  for (const key of ['curves', 'supportedCurves', 'interpolatedCurves']) {
    if (map[key]) map[key] = translate(map[key], d, gain);
  }
}
