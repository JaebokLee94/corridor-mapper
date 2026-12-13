// Nodes are different lookback times on the same measured echo track. All inputs
// are in metres. Centring at the latest ellipse midpoint makes the network
// invariant to world translation. Reordering the endpoints leaves its features
// and the spatial interpretation of the predicted angle unchanged.
import weights from './models/temporal-gat.mjs?v=20261208-upper-map-speed';
import { createAttentionGpu } from './temporal-gat-gpu.mjs?v=20261213-gat-adapter';
import { minimumAssignment } from './range-assignment.mjs';
import { refineGatContacts } from './gat-gpr.mjs';
import { extendTrajectoryDomain } from './trajectory-domain.mjs';
const lags = [0, 1, 2, 4, 8, 14, 22],
  width = 15;
function ellipse(row) {
  const [ax, ay, bx, by, r] = row,
    dx = bx - ax,
    dy = by - ay,
    d = Math.hypot(dx, dy),
    u = d ? dx / d : 1,
    v = d ? dy / d : 0;
  const a = Math.max(r, d + 0.0001) / 2,
    b = Math.sqrt(Math.max(0.001, a * a - (d * d) / 4)),
    diff = a - b;
  return { x: (ax + bx) / 2, y: (ay + by) / 2, xx: b + diff * u * u, xy: diff * u * v, yy: b + diff * v * v };
}
class MeasuredEchoHistory {
  constructor() {
    this.links = new Map();
  }
  each(wire, visit) {
    for (const c of wire.configs) {
      const key = c.i + ',' + c.j,
        prev = this.links.get(key) ?? [];
      const size = Math.max(prev.length, c.paths.length),
        indices = Array(c.paths.length).fill(-1);
      if (prev.length && c.paths.length) {
        for (const [i, j] of minimumAssignment(size, size, (i, j) =>
          i < c.paths.length && j < prev.length ? Math.abs(c.paths[i].dHat - prev[j][0][4]) : 2
        ))
          if (i < c.paths.length && j < prev.length && Math.abs(c.paths[i].dHat - prev[j][0][4]) <= 2)
            indices[i] = j;
      }
      const now = c.paths.map((p, i) => {
        const track = [[...c.pHat_i, ...c.pHat_j, p.dHat], ...(prev[indices[i]] ?? []).slice(0, 22)];
        if (track.length >= 4) visit(track, c, i);
        return track;
      });
      this.links.set(key, now);
    }
  }
}
function measuredNodes(track) {
  const now = track[0],
    a0 = ellipse(now),
    out = new Float32Array(lags.length * width),
    r = now[4];
  const flip = now[2] - now[0] < 0 || (now[2] === now[0] && now[3] < now[1]) ? -1 : 1;
  for (let j = 0; j < lags.length; j++) {
    const k = Math.min(lags[j], track.length - 1),
      row = track[k],
      [ax, ay, bx, by, d] = row;
    const mx = (ax + bx) / 2 - a0.x,
      my = (ay + by) / 2 - a0.y;
    const dx = flip * (bx - ax),
      dy = flip * (by - ay),
      m = Math.hypot(mx, my),
      s = Math.max(0.5, m),
      ell = ellipse(row);
    out.set(
      [
        mx / 12,
        my / 12,
        dx / 15,
        dy / 15,
        d / 50,
        (d - r) / 10,
        (d - r) / s,
        mx / s,
        my / s,
        ell.xx / 30,
        ell.xy / 12,
        ell.yy / 30,
        k / 22,
        Math.min(1, k / Math.max(1, lags[j])),
        Math.min(1, track.length / 23)
      ],
      j * width
    );
  }
  return out;
}
function contactFromAngle(row, theta) {
  const q = ellipse(row),
    sx = Math.sin(theta),
    sy = Math.cos(theta);
  return [q.x + q.xx * sx + q.xy * sy, q.y + q.xy * sx + q.yy * sy];
}
// Matrix dimensions and biases are fixed by the frozen attention checkpoint.
// Inference allocates a few hundred scalar values for each measured echo.
function layer(weights, name) {
  const w = weights[name + '.weight'],
    b = weights[name + '.bias'],
    stride = w[0].length,
    data = Float32Array.from(w.flat());
  return (x, from, out, to) => {
    for (let i = 0; i < b.length; i++) {
      let v = b[i];
      for (let j = 0; j < stride; j++) v += data[i * stride + j] * x[from + j];
      out[to + i] = v;
    }
  };
}
function compileAttention(w) {
  const enc = layer(w, 'enc'),
    query = layer(w, 'query'),
    key = layer(w, 'key'),
    hidden = layer(w, 'hidden'),
    head = layer(w, 'head'),
    d = w['enc.bias'].length;
  const z = new Float32Array(d * 7),
    q = new Float32Array(d),
    k = new Float32Array(d),
    logits = new Float32Array(7),
    state = new Float32Array(4 * d);
  const h = new Float32Array(w['hidden.bias'].length),
    out = new Float32Array(2);
  return (nodes) => {
    for (let i = 0; i < 7; i++) {
      enc(nodes, 15 * i, z, i * d);
      for (let j = i * d; j < (i + 1) * d; j++) z[j] = Math.tanh(z[j]);
    }
    query(z, 0, q, 0);
    let max = -Infinity;
    for (let i = 0; i < 7; i++) {
      key(z, d * i, k, 0);
      let v = 0;
      for (let j = 0; j < d; j++) v += q[j] * k[j];
      v = v / Math.sqrt(d) + w.lag[i];
      logits[i] = v;
      max = Math.max(max, v);
    }
    let sum = 0;
    for (let i = 0; i < 7; i++) {
      logits[i] = Math.exp(logits[i] - max);
      sum += logits[i];
    }
    for (let j = 0; j < d; j++) {
      let s = 0;
      for (let i = 0; i < 7; i++) s += (logits[i] / sum) * z[i * d + j];
      state[j] = z[j];
      state[d + j] = s;
      state[2 * d + j] = z[3 * d + j];
      state[3 * d + j] = z[6 * d + j];
    }
    hidden(state, 0, h, 0);
    for (let j = 0; j < h.length; j++) h[j] /= 1 + Math.exp(-h[j]);
    head(h, 0, out, 0);
    return [2.1 * Math.tanh(out[0]), 0.2 + Math.log1p(Math.exp(out[1]))];
  };
}
const physical = { mu: [0, 0, 0], sd: [1, 1, 1] };
function observedContact(track, predict, rangeFit) {
  return predictedContact(track, predict(measuredNodes(track)), rangeFit);
}
function predictedContact(track, [a, s], rangeFit) {
  const raw = contactFromAngle(track[0], a);
  if (!rangeFit) return [...raw, s, ...raw];
  const contacts = Float64Array.from(track.slice(0, 4).flatMap((row) => contactFromAngle(row, a)));
  refineGatContacts(track.slice(0, 4), contacts, physical);
  return [...raw, s, contacts[0], contacts[1]];
}
function weightedMedian(values, total) {
  let accumulated = 0;
  for (const p of values.sort((a, b) => a.y - b.y)) {
    accumulated += p.w;
    if (accumulated >= total / 2) return p.y;
  }
  return values.at(-1).y;
}
// Accumulate weighted x and total weight in original arrival order. Sorting y
// for a median must not change that order for the next prefix.
function updateBins(groups, contacts, { bin, blend, cut, correctionScale }) {
  let changed = false;
  for (const [a, b, conf, c, d] of contacts) {
    if (conf > cut) continue;
    const weight = blend / (1 + ((c - a) ** 2 + (d - b) ** 2) / (correctionScale * correctionScale));
    const x = a + (c - a) * weight,
      y = b + (d - b) * weight,
      id = Math.floor(x / bin),
      w = 1 / (0.5 + conf) ** 2;
    let g = groups.get(id);
    if (!g) {
      g = { total: 0, sumX: 0, values: [], center: null };
      groups.set(id, g);
    }
    g.total += w;
    g.sumX += w * x;
    g.values.push({ y, w });
    g.center = null;
    if (g.values.length >= 2) changed = true;
  }
  return changed;
}
// One robust inducing point per supported x bin. Solve (K+noise I)alpha=y-mean
// with O(k²) memory and O(k³) work when the observed centers change.
function fitSpatialGP(groups, { length, noise }) {
  const centers = [];
  for (const g of groups.values()) {
    if (g.values.length < 2) continue;
    g.center ??= [g.sumX / g.total, weightedMedian(g.values, g.total), g.values.length];
    centers.push(g.center);
  }
  centers.sort((a, b) => a[0] - b[0]);
  const k = centers.length;
  if (k < 2) return null;
  const L = new Float64Array(k * k),
    a = new Float64Array(k),
    mu = centers.reduce((s, c) => s + c[1], 0) / k,
    inv = -0.5 / (length * length);
  for (let i = 0; i < k; i++) {
    for (let j = 0; j <= i; j++) {
      let v = Math.exp(inv * (centers[i][0] - centers[j][0]) ** 2);
      if (i === j) v += noise / Math.sqrt(Math.min(25, centers[i][2]));
      for (let t = 0; t < j; t++) v -= L[i * k + t] * L[j * k + t];
      L[i * k + j] = i === j ? Math.sqrt(Math.max(v, 1e-12)) : v / L[j * k + j];
    }
    let v = centers[i][1] - mu;
    for (let j = 0; j < i; j++) v -= L[i * k + j] * a[j];
    a[i] = v / L[i * k + i];
  }
  for (let i = k - 1; i >= 0; i--) {
    let v = a[i];
    for (let j = i + 1; j < k; j++) v -= L[j * k + i] * a[j];
    a[i] = v / L[i * k + i];
  }
  return { centers, a, mu, inv };
}
function sampleSpatialGP(fit, limits, maxGap) {
  if (!fit || !limits) return [];
  const { centers, a, mu, inv } = fit, k = centers.length;
  const curves = [];
  let start = 0;
  for (let i = 1; i <= k; i++) {
    if (i < k && centers[i][0] - centers[i - 1][0] <= maxGap) continue;
    const lo = Math.max(limits[0], centers[start][0]),
      hi = Math.min(limits[1], centers[i - 1][0]);
    start = i;
    if (hi - lo < 0.25) continue;
    const count = Math.ceil((hi - lo) / 0.35),
      curve = [];
    for (let j = 0; j <= count; j++) {
      const x = lo + ((hi - lo) * j) / count;
      let y = mu;
      for (let t = 0; t < k; t++) y += a[t] * Math.exp(inv * (x - centers[t][0]) ** 2);
      curve.push([x, y]);
    }
    curves.push(curve);
  }
  return curves;
}
class TemporalGatGpr {
  constructor(w, options) {
    this.weights = w;
    this.predict = compileAttention(w);
    this.tracks = new MeasuredEchoHistory();
    this.pendingContacts = [];
    this.bins = new Map();
    this.options = options;
    this.gatMs = 0;
    this.gprMs = 0;
    this.curve = [];
    this.maxGraphRows = 0;
  }
  observe(wire) {
    this.limits = extendTrajectoryDomain(this.limits, wire.configs);
    this.t = wire.t;
    const start = performance.now();
    let rows = 0;
    this.tracks.each(wire, (track) => {
      this.pendingContacts.push(observedContact(track, this.predict, this.options.rangeFit));
      rows++;
    });
    this.maxGraphRows = Math.max(this.maxGraphRows, rows * 7);
    this.gatMs += performance.now() - start;
  }
  estimate() {
    const start = performance.now();
    if (updateBins(this.bins, this.pendingContacts, this.options))
      this.gp = fitSpatialGP(this.bins, this.options);
    this.pendingContacts.length = 0;
    // Vehicle positions can extend the reporting domain even on frames without an echo.
    this.curve = sampleSpatialGP(this.gp, this.limits, this.options.maxGap);
    this.gprMs += performance.now() - start;
    return { curves: this.curve, candidates: [] };
  }
  step(wire) {
    this.observe(wire);
    return this.estimate();
  }
  async useGpu() {
    if (this.closed) return false;
    try {
      const gpu = await createAttentionGpu(this.weights, this.predict);
      if (this.closed) {
        gpu.close();
        return false;
      }
      this.gpu = gpu;
      return true;
    } catch (error) {
      this.gpuFallbackReason = String(error.message ?? error);
      return false;
    }
  }
  async observeAsync(wire) {
    if (!this.gpu) return this.observe(wire);
    this.limits = extendTrajectoryDomain(this.limits, wire.configs);
    this.t = wire.t;
    const start = performance.now(),
      tracks = [];
    this.tracks.each(wire, (track) => tracks.push(track));
    this.maxGraphRows = Math.max(this.maxGraphRows, tracks.length * 7);
    if (!tracks.length) return;
    const nodes = new Float32Array(105 * tracks.length);
    tracks.forEach((track, i) => nodes.set(measuredNodes(track), i * 105));
    let values;
    try {
      values = await this.gpu.predict(nodes);
    } catch (error) {
      if (this.closed) throw error;
      this.gpuFallbackReason = String(error.message ?? error);
      this.gpuCallsBeforeLoss = this.gpu.completedCalls;
      this.gpu.close();
      this.gpu = null;
    }
    for (let i = 0; i < tracks.length; i++) {
      const p = values?.subarray(2 * i, 2 * i + 2) ?? this.predict(nodes.subarray(105 * i, 105 * i + 105));
      this.pendingContacts.push(predictedContact(tracks[i], p, this.options.rangeFit));
    }
    this.gatMs += performance.now() - start;
  }
  async stepAsync(wire) {
    await this.observeAsync(wire);
    return this.estimate();
  }
  close() {
    this.closed = true;
    this.gpu?.close();
  }
}

// One shared estimator for each route and supported fleet. Range Fit uses
// the same checkpoint and can adjust its contact using the four newest echoes.
// The bounded correction weight is the Cauchy weight at a 0.75 m scale.
export function createTemporalGatGpr({ rangeFit = false, checkpoint = weights, parameters } = {}) {
  return new TemporalGatGpr(checkpoint, {
    rangeFit,
    bin: 1.5,
    length: 6,
    noise: 0.12,
    maxGap: 10,
    cut: 100,
    correctionScale: 0.75,
    ...parameters,
    blend: rangeFit ? 1 : 0
  });
}
