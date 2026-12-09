import { distanceChart, orthogonalRegistrations } from './refinement.mjs?v=20261209-joint-direct';
import { solveNormal } from '../temporal-wall/spatial/bundle.mjs?v=20261209-joint-direct';

export const mean = (a) => a.reduce((s, x) => s + x, 0) / a.length;
export const centroid = (p) => [mean(p.map((q) => q[0])), mean(p.map((q) => q[1]))];
const minus = (p, c) => p.map(([x, y]) => [x - c[0], y - c[1]]);
export function normal(size) {
  const matrix = new Float64Array(size * size),
    rhs = new Float64Array(size);
  return {
    add(ids, jac, error, weight) {
      for (let a = 0; a < ids.length; a++) {
        const i = ids[a],
          w = weight * jac[a];
        rhs[i] -= w * error;
        for (let b = 0; b < ids.length; b++)
          if (ids[b] <= i) matrix[i * size + ids[b]] += w * jac[b];
      }
    },
    solve: () => solveNormal(matrix, rhs),
  };
}
export function directResiduals(sys, p, wire) {
  for (const { i, j, dHat } of wire.slamDirectRanges) {
    const a = i - 1,
      b = j - 1,
      dx = p[a][0] - p[b][0],
      dy = p[a][1] - p[b][1];
    const r = Math.max(0.0001, Math.hypot(dx, dy)),
      x = dx / r,
      y = dy / r;
    sys.add([2 * a, 2 * a + 1, 2 * b, 2 * b + 1], [x, y, -x, -y], r - dHat, 1);
  }
}
// N x 2 in metres. Resolve MDS gauge against the causal prior, then minimize
// pair-length SSE plus a quadratic registration prior. O(N³) per iteration.
export function shape(wire, base, chart) {
  const n = base.length,
    c = centroid(base),
    rel = minus(base, c);
  if (!chart) {
    const d = Array.from({ length: n }, () => new Float64Array(n));
    for (const { i, j, dHat } of wire.slamDirectRanges) d[i - 1][j - 1] = d[j - 1][i - 1] = dHat;
    chart = distanceChart(d);
  }
  const [a, b] = orthogonalRegistrations(chart, rel);
  const loss = (u) =>
    u.reduce((s, [x, y], i) => s + (x - rel[i][0]) ** 2 + (y - rel[i][1]) ** 2, 0);
  let p = (loss(a) < loss(b) ? a : b).map(([x, y]) => [x + c[0], y + c[1]]);
  for (let round = 0; round < 4; round++) {
    const sys = normal(2 * n);
    for (let i = 0; i < n; i++)
      for (let k = 0; k < 2; k++) sys.add([2 * i + k], [1], p[i][k] - base[i][k], 0.35);
    directResiduals(sys, p, wire);
    const step = sys.solve();
    p = p.map(([x, y], i) => [x + step[i * 2], y + step[i * 2 + 1]]);
  }
  return p;
}

// Per-car features of current and earlier measurements for frame registration.
// The learned prior never sees reference positions, wall coordinates or motion sensors.
export class FrameFeatures {
  constructor(route) {
    this.route = route;
  }
  step(wire, base, q) {
    const n = q.length,
      t = wire.t - 1,
      c = centroid(q),
      rel = minus(q, c);
    if (!t) {
      this.first = q;
      this.origin = wire.slamAnchorStart;
    }
    const rows = q.map(() => []),
      observed = q.map(() => []);
    const links = Array.from({ length: n }, () => new Float64Array(n));
    for (const { i, j, dHat } of wire.slamDirectRanges)
      links[i - 1][j - 1] = links[j - 1][i - 1] = dHat;
    for (const { i, j, paths } of wire.configs) {
      const a = i - 1,
        b = j - 1,
        d = links[a][b];
      const r = paths
        .filter((z) => z.dHat > 0)
        .map((z) => z.dHat)
        .sort((x, y) => x - y);
      if (r.length) {
        const h = 0.5 * Math.sqrt(Math.max(0, r[0] * r[0] - d * d));
        for (const k of [a, b]) observed[k].push([h, r.length, r.at(-1) - r[0]]);
      }
      for (const [m, k] of [
        [a, b],
        [b, a],
      ]) {
        const dx = q[m][0] - q[k][0],
          dy = q[m][1] - q[k][1];
        const e = Math.hypot(base[m][0] - base[k][0], base[m][1] - base[k][1]) - d;
        rows[m].push([
          d,
          e,
          (e * dx) / (d + 0.2 || 1),
          (e * dy) / (d + 0.2 || 1),
          Math.abs(dx),
          Math.abs(dy),
        ]);
      }
    }
    const state = q.map(([x, y], i) => {
      const obs = observed[i],
        h = obs.map((z) => z[0]);
      const spec = h.length
        ? [
            h.length,
            mean(h),
            Math.min(...h),
            Math.max(...h),
            mean(obs.map((z) => z[1])),
            mean(obs.map((z) => z[2])),
          ]
        : [0, 0, 0, 0, 0, 0];
      return [
        x - t,
        y,
        ...rel[i],
        x - base[i][0],
        y - base[i][1],
        ...spec,
        ...Array.from({ length: 6 }, (_, j) =>
          rows[i].length ? mean(rows[i].map((z) => z[j])) : 0,
        ),
      ];
    });
    const global = state[0].map((_, k) => mean(state.map((row) => row[k])));
    const result = state.map((row, i) => [
      n,
      t / 100,
      Number(this.route === 'straight'),
      Number(this.route === 'random'),
      Number(i === 0),
      ...this.origin,
      ...this.first[i],
      ...row,
      ...global,
      ...[1, 5, 15].flatMap((lag) => {
        const old = this.history?.at(-Math.min(lag, this.history.length))?.[i] ?? row;
        return [0, 1, 2, 3, 6, 7, 12].map((k) => row[k] - old[k]);
      }),
    ]);
    this.history ??= [];
    this.history.push(state);
    if (this.history.length > 15) this.history.shift();
    return result;
  }
}
