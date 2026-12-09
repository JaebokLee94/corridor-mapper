import { FrameFeatures, mean, centroid, normal, shape, directResiduals } from './shape.mjs?v=20261209-joint-direct';
import { BundleWall } from '../temporal-wall/spatial/bundle.mjs?v=20261209-joint-direct';
import { policy } from './profile.mjs?v=20261209-joint-direct';
import { refineMap } from './profile-infer.mjs?v=20261209-joint-direct';
import { BistaticWallEvidence, sampleCurves } from '../temporal-wall/spatial/geometry.mjs';
import W from './registration-weights.mjs?v=20261209-joint-direct';

const clamp = (x, lo, hi) => Math.max(lo, Math.min(hi, x));
const sigmoid = (x) => 1 / (1 + Math.exp(-x));
function linear(x, key) {
  const bias = W[key.replace('weight', 'bias')];
  return W[key].map((row, i) => {
    let s = bias[i];
    for (let j = 0; j < x.length; j++) s += row[j] * x[j];
    return s;
  });
}
// Causal registration prior. One 48-vector per vehicle, pooling only within this packet.
export class Registration {
  constructor(n, route) {
    this.features = new FrameFeatures(route);
    this.hidden = Array.from({ length: n }, () => new Float64Array(48));
  }
  step(wire, base, q) {
    const rows = this.features.step(wire, base, q);
    this.hidden = rows.map((row, i) => {
      const x = row.map((v, k) => clamp((v - W.mu[k]) * W.inv[k], -6, 6));
      const old = this.hidden[i],
        a = linear(x, 'gru.weight_ih_l0'),
        b = linear(old, 'gru.weight_hh_l0');
      return old.map((v, k) => {
        const reset = sigmoid(a[k] + b[k]),
          update = sigmoid(a[k + 48] + b[k + 48]);
        return update * v + (1 - update) * Math.tanh(a[k + 96] + reset * b[k + 96]);
      });
    });
    const pool = Array.from(this.hidden[0], (_, k) => mean(this.hidden.map((row) => row[k])));
    return this.hidden.map((h) => {
      const mid = linear([...h, ...pool], 'head.0.weight').map((x) => x * sigmoid(x));
      return linear(mid, 'head.3.weight');
    });
  }
}

const knots = 26,
  dx = 4;
function shift(x, offset) {
  const u = clamp(x / dx, 0, knots - 1),
    k = Math.min(knots - 2, Math.floor(u));
  return offset[k] + (u - k) * (offset[k + 1] - offset[k]);
}
// Linearize reflected lengths at interior stationary contacts. Both minima
// and maxima can generate echoes. Ignore artificial endpoints and missing support.
function echoResiduals(sys, poses, wire, profile, offset, weight) {
  const n = poses.length,
    m = 2 * n;
  const y = profile.map((h, x) => h + shift(x, offset));
  const lengths = poses.map(([px, py]) => y.map((h, x) => Math.hypot(x - px, h - py)));
  for (const { i, j, paths } of wire.configs) {
    if (!paths.length) continue;
    const a = i - 1,
      b = j - 1,
      A = lengths[a],
      B = lengths[b],
      contacts = [];
    for (let x = 1; x < 100; x++) {
      const r = A[x] + B[x];
      if (
        (r - A[x - 1] - B[x - 1]) * (r - A[x + 1] - B[x + 1]) >= 0 &&
        y[x] > Math.max(poses[a][1], poses[b][1])
      )
        contacts.push(x);
    }
    for (const { dHat } of paths) {
      let x = -1,
        residual = 4;
      for (const k of contacts) {
        const e = A[k] + B[k] - dHat;
        if (Math.abs(e) < Math.abs(residual)) {
          x = k;
          residual = e;
        }
      }
      if (x < 0) continue;
      const u = x / dx,
        k = Math.floor(u),
        s = u - k;
      const ax = (poses[a][0] - x) / A[x],
        ay = (poses[a][1] - y[x]) / A[x];
      const bx = (poses[b][0] - x) / B[x],
        by = (poses[b][1] - y[x]) / B[x];
      const dh = -ay - by;
      sys.add(
        [2 * a, 2 * a + 1, 2 * b, 2 * b + 1, m + k, m + k + 1],
        [ax, ay, bx, by, dh * (1 - s), dh * s],
        residual,
        weight / Math.max(1, Math.abs(residual) / 0.8),
      );
    }
  }
}

// Optimize N vehicle positions and 26 vertical wall corrections together.
// Huber echo loss + direct-length SSE + Gaussian pose/wall priors and wall smoothness.
// The translation and rotation of the fleet are free through the N pose variables.
// O((2N+26)^3 + 101*N²) time, O((2N+26)^2 + 101*N) temporary storage.
function jointFit(wire, prior, profile, previous, options) {
  const n = prior.length,
    m = 2 * n,
    offset = new Float64Array(knots);
  let poses = prior;
  for (let pass = 0; pass < 3; pass++) {
    const sys = normal(m + knots);
    directResiduals(sys, poses, wire);
    echoResiduals(sys, poses, wire, profile, offset, options.echo);
    for (let i = 0; i < n; i++)
      for (let k = 0; k < 2; k++) {
        const fixed = wire.t === 1 && !i;
        sys.add([2 * i + k], [1], poses[i][k] - prior[i][k], fixed ? 1e8 : options.pose);
      }
    for (let k = 0; k < knots; k++) {
      sys.add([m + k], [1], offset[k], 1.5);
      if (k) sys.add([m + k - 1, m + k], [-1, 1], offset[k] - offset[k - 1], 4);
    }
    const step = sys.solve();
    poses = poses.map(([x, y], i) => [
      Math.max(previous ? previous[i][0] + 0.0001 : -Infinity, x + step[2 * i]),
      y + step[2 * i + 1],
    ]);
    if (wire.t === 1) poses[0] = wire.slamAnchorStart.slice();
    for (let k = 0; k < knots; k++) offset[k] += step[m + k];
  }
  return { poses, offset };
}

// Carry the estimated change of world coordinates to the wall using local
// averages of previously visited fleet centres. Every input belongs to this prefix.
function transport(history, gain) {
  if (!gain) return (curves) => curves;
  const offsets = Array.from({ length: 101 }, (_, x) => {
    let w = 1,
      dx = 0,
      dy = 0;
    for (const [centre, a, b] of history) {
      const s = Math.exp(-0.5 * ((x - centre) / 9) ** 2);
      dx += s * a;
      dy += s * b;
      w += s;
    }
    return [(gain * dx) / w, (gain * dy) / w];
  });
  return (curves) =>
    curves.map((line) =>
      line.map(([x, y]) => {
        const u = clamp(x, 0, 100),
          i = Math.min(99, Math.floor(u)),
          a = offsets[i],
          b = offsets[i + 1];
        return [x + a[0] + (u - i) * (b[0] - a[0]), y + a[1] + (u - i) * (b[1] - a[1])];
      }),
    );
}
export class JointDirect {
  constructor(n, route) {
    this.route = route;
    this.evidence = new BistaticWallEvidence();
    this.n = n;
    this.options = policy(n);
    this.registration = new Registration(n, route);
    this.history = [];
    this.wall = new BundleWall();
  }
  step(wire, report, chart) {
    const base = report.estimatedPoses,
      n = this.n,
      o = this.options;
    if (
      base?.length !== n ||
      !base?.every((p) => p?.every(Number.isFinite)) ||
      wire.slamDirectRanges?.length !== (n * (n - 1)) / 2
    )
      this.disabled = true;
    if (this.disabled) {
      if (!this.previous || base?.length !== n) return report;
      this.previous = base.map((p, i) =>
        p && this.previous[i] ? [Math.max(this.previous[i][0] + 0.0001, p[0]), p[1]] : p,
      );
      return { ...report, estimatedPoses: this.previous };
    }
    const q = shape(wire, base, chart),
      delta = this.registration.step(wire, base, q);
    const prior = q.map(([x, y], i) => [x + o.gain * delta[i][0], y + o.gain * delta[i][1]]);
    if (wire.t === 1) prior[0] = wire.slamAnchorStart.slice();
    const refresh = this.native !== report.curves;
    if (refresh) {
      this.native = report.curves;
      this.move = transport(this.history, o.transport);
      this.profile = sampleCurves(this.move(this.native));
    }
    const { poses, offset } = jointFit(wire, prior, this.profile, this.previous, o);
    const c = centroid(base),
      z = centroid(poses);
    this.history.push([c[0], z[0] - c[0], z[1] - c[1]]);
    this.previous = poses;
    this.evidence.observe(wire, poses);
    if (o.map) this.wall.observe(wire, poses);
    if (refresh) {
      const correction = o.map
        ? this.wall.adjust(this.move(this.native), true)
        : new Float64Array(knots);
      const apply = (lines) =>
        this.move(lines).map((line) =>
          line.map(([x, y]) => [x, y + o.map * shift(x, correction) + 0.2 * shift(x, offset)]),
        );
      this.output = { curves: apply(report.curves) };
      for (const key of ['supportedCurves', 'interpolatedCurves'])
        if (report[key]) this.output[key] = apply(report[key]);
      refineMap(this.evidence, this.output, n, this.route, 1);
    }
    return { ...report, ...this.output, estimatedPoses: poses };
  }
}
