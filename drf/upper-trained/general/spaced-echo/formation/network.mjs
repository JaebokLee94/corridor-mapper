// Inputs are this frame's reflected lengths per identified pair and the native [vehicle, 2] positions in metres.
// The output preserves each native x and estimates y. GRU state is retained per vehicle and per ensemble member.
// Each update uses the current and previous observations, and elapsed t/99 is independent of the requested prefix.
import { EchoFeatures } from './features.mjs';
function linear(x, w, b) {
  const o = new Float64Array(b.data.length),
    c = x.length;
  for (let j = 0; j < o.length; j++) {
    let s = b.data[j],
      k0 = j * c;
    for (let k = 0; k < c; k++) s += w.data[k0 + k] * x[k];
    o[j] = s;
  }
  return o;
}
function layerNorm(x, w, b) {
  let m = 0,
    v = 0;
  for (const z of x) m += z / x.length;
  for (const z of x) v += (z - m) ** 2 / x.length;
  for (let i = 0; i < x.length; i++)
    x[i] = ((x[i] - m) / Math.sqrt(v + 1e-5)) * w.data[i] + b.data[i];
  return x;
}
const sigmoid = (x) => 1 / (1 + Math.exp(-x));
function silu(x) {
  for (let i = 0; i < x.length; i++) x[i] *= sigmoid(x[i]);
  return x;
}
const avg = (v) => v.reduce((a, b) => a + b, 0) / v.length;
function pool(rows) {
  const sum = new Float64Array(rows[0].length),
    hi = new Float64Array(sum.length).fill(-Infinity);
  for (const v of rows)
    for (let j = 0; j < v.length; j++) {
      sum[j] += v[j] / rows.length;
      hi[j] = Math.max(hi[j], v[j]);
    }
  return [sum, hi];
}
class Head {
  constructor(weights, key) {
    this.w = (k) => weights[key + '/' + k];
    this.states = [];
  }
  aff(x, k) {
    return linear(x, this.w(k + '.weight'), this.w(k + '.bias'));
  }
  norm(x, k) {
    return layerNorm(x, this.w(k + '.weight'), this.w(k + '.bias'));
  }
  recurrent(input, name, id) {
    const states = (this.states[id] ??= []);
    let v = input;
    for (let i = 0; i < 2; i++) {
      const w = this.w(name + '.weight_hh_l' + i),
        d = w.shape[1],
        old = states[i] ?? new Float64Array(d);
      const a = linear(v, this.w(name + '.weight_ih_l' + i), this.w(name + '.bias_ih_l' + i)),
        b = linear(old, w, this.w(name + '.bias_hh_l' + i));
      v = new Float64Array(d);
      for (let j = 0; j < d; j++) {
        const r = sigmoid(a[j] + b[j]),
          z = sigmoid(a[j + d] + b[j + d]);
        v[j] = z * old[j] + (1 - z) * Math.tanh(a[j + 2 * d] + r * b[j + 2 * d]);
      }
      states[i] = v;
    }
    return v;
  }
}
class Travel extends Head {
  step(edges, g, t) {
    const f = edges.map((e) => silu(this.aff(silu(this.aff(e, 'edge.0')), 'edge.2'))),
      [m, hi] = pool(f);
    const x = silu(this.norm(this.aff([...m, ...hi, ...g], 'encode.0'), 'encode.1')),
      state = this.recurrent(x, 'gru', 0);
    const u = t / 99,
      res = this.aff(
        silu(
          this.aff(
            [...x, ...state, u, Math.sin(Math.PI * u), Math.cos(Math.PI * u)],
            'position.0',
          ),
        ),
        'position.2',
      )[0];
    return 0.94 * t + 24 * Math.tanh(res) * Math.min(t / 6, 1);
  }
}
// Pool incident pair embeddings by vehicle, then update a shared two-layer recurrent model separately for each vehicle.
class Formation extends Head {
  step(edges, g, starts, c, b, t) {
    const N = starts.length,
      X = avg(starts.map((p) => p[0])),
      Y = avg(starts.map((p) => p[1])),
      nodes = starts.map(() => []);
    this.initial ??= edges;
    let k = 0;
    for (let i = 0; i < N; i++)
      for (let j = i + 1; j < N; j++, k++) {
        const d = edges[k],
          r0 = this.initial[k][0],
          valid = d[4] * this.initial[k][4];
        for (const [id, s] of [
          [i, 1],
          [j, -1],
        ]) {
          const raw = [...d, d[5] * s, d[6] * s, (d[0] - r0) * valid, r0, valid];
          const h = silu(this.norm(this.aff(raw, 'edge.0'), 'edge.1'));
          nodes[id].push(silu(this.aff(h, 'edge.3')));
        }
      }
    const u = t / 99,
      warm = Math.min(t / 4, 1),
      z = [
        u,
        Math.sin(Math.PI * u),
        Math.cos(Math.PI * u),
        c / 95,
        b / 95,
        (c - b) / 12,
        t ? c - this.c : 0,
        t ? b - this.b : 0,
        1,
      ];
    this.c = c;
    this.b = b;
    const enc = nodes.map((rows, i) => {
      const [a, max] = pool(rows),
        [x, y] = starts[i],
        f = [x / 5, y / 20, (x - X) / 4, (y - Y) / 12];
      return silu(
        this.norm(this.aff([...a, ...max, ...g, ...z, ...f], 'encoder.0'), 'encoder.1'),
      );
    });
    const mean = pool(enc)[0],
      hist = enc.map((v, i) => this.recurrent([...v, ...mean], 'memory', i)),
      group = pool(hist)[0];
    const loc = enc.map((v, i) =>
      this.aff(silu(this.aff([...v, ...hist[i], ...group], 'local.0')), 'local.2'),
    );
    return starts.map((point, i) => point[1] + 14 * Math.tanh(loc[i][0]) * warm);
  }
}
export class LateralEstimate {
  constructor(weights, starts, route) {
    this.starts = starts.map((p) => p.slice());
    this.startX = avg(starts.map((p) => p[0]));
    this.geometry = [
      +(route === 'upper'),
      +(route === 'random'),
      0,
      starts.length / 10,
      this.startX / 5,
      avg(starts.map((p) => p[1])) / 20,
    ];
    this.travel = [0, 1].map((i) => new Travel(weights, 'fitplus/' + i));
    this.formation = [0, 1].map((i) => new Formation(weights, 'fleet/' + i));
    this.t = 0;
  }
  step(reflections, nativePoses) {
    this.features ??= new EchoFeatures(this.starts);
    return this.stepFeatures(this.features.step(reflections), nativePoses);
  }
  stepFeatures(f, nativePoses) {
    const g = [...f.geom, ...this.geometry],
      t = this.t++;
    // Both summaries are estimated from available reflections, initial positions and elapsed updates.
    const travel = avg(this.travel.map((m) => m.step(f.edge, g, t)));
    const publicTravel = avg(nativePoses.map((p) => p[0])) - this.startX;
    const ys = this.formation.map((m) =>
      m.step(f.edge, g, this.starts, travel, publicTravel, t),
    );
    if (t === 0) return nativePoses;
    return nativePoses.map(([x, y], i) => [x, y + ((ys[0][i] + ys[1][i]) / 2 - y)]);
  }
}
