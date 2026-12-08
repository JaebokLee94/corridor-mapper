// Survey [N,2] and a time-ordered sequence of bistatic echo lengths (metres).
// Receivers use one shared model across all routes and both fleet sizes. A single
// update costs O(N² h²). The convolutional path caches 126 hidden vectors
// per vehicle across six layers, the recurrent path one hidden vector per vehicle.
const sigmoid = x => 1 / (1 + Math.exp(-x));
const silu = x => x * sigmoid(x);
const average = rows => rows[0].map((_, j) => rows.reduce((sum, row) => sum + row[j] / rows.length, 0));
const maximum = rows => rows[0].map((_, j) => Math.max(...rows.map(row => row[j])));

function affine(weights, name, x) {
  const bias = weights[name + '.bias'].data, matrix = weights[name + '.weight'].data;
  return Array.from(bias, (b, i) => {
    let y = b;
    for (let j = 0; j < x.length; j++) y += matrix[i * x.length + j] * x[j];
    return y;
  });
}
function norm(weights, name, x) {
  const mean = x.reduce((s, v) => s + v / x.length, 0);
  const inv = 1 / Math.sqrt(x.reduce((s, v) => s + (v - mean) ** 2 / x.length, 0) + 1e-5);
  return x.map((v, j) => (v - mean) * inv * weights[name + '.weight'].data[j] + weights[name + '.bias'].data[j]);
}
function recurrent(weights, x, h) {
  const h0 = h || Array(48).fill(0);
  function gate(side, v) {
    const out = Array.from(weights['memory.bias_' + side + '_l0'].data);
    const w = weights['memory.weight_' + side + '_l0'].data;
    for (let i = 0; i < out.length; i++) {
      for (let j = 0; j < v.length; j++) out[i] += w[i * v.length + j] * v[j];
    }
    return out;
  }
  const a = gate('ih', x), b = gate('hh', h0);
  return h0.map((v, j) => {
    const z = sigmoid(a[48 + j] + b[48 + j]);
    return z * v + (1 - z) * Math.tanh(a[96 + j] + sigmoid(a[j] + b[j]) * b[96 + j]);
  });
}
function temporal(weights, x, history) {
  for (let level = 0; level < 6; level++) {
    const prefix = 'blocks.' + level, gap = 2 ** level, data = history[level];
    const a = norm(weights, prefix + '.norm', x);
    const dw = weights[prefix + '.dw.weight'].data, bias = weights[prefix + '.dw.bias'].data;
    const convolved = a.map((v, i) => bias[i] + dw[i * 3] * (data.at(-2 * gap)?.[i] ?? 0) +
      dw[i * 3 + 1] * (data.at(-gap)?.[i] ?? 0) + dw[i * 3 + 2] * v);
    const residual = affine(weights, prefix + '.mix.2', affine(weights, prefix + '.mix.0', convolved).map(silu));
    x = x.map((v, i) => v + residual[i]);
    data.push(a);
    if (data.length > 2 * gap) data.shift();
  }
  return x;
}
export class CausalEchoObserver {
  constructor(weights, kind, starts) {
    this.w = weights;
    this.kind = kind;
    this.starts = starts.map(p => p.slice());
    this.center = average(starts);
    this.t = 0;
    this.memory = starts.map(() => undefined);
    this.history = starts.map(() => Array.from({length:6}, () => []));
    this.travel = starts.map(() => 0);
  }
  step({edge, geom}) {
    const w = this.w, t = this.t++, u = t / 99, n = this.starts.length;
    this.first ??= edge.map(row => row.slice());
    const rows = Array.from({length:n}, () => []);
    let k = 0;
    for (let i = 0; i < n; i++) for (let j = i + 1; j < n; j++, k++) {
      const e = edge[k], f = this.first[k], both = e[4] * f[4];
      for (const [a, sign] of [[i, 1], [j, -1]]) {
        const msg = [...e.slice(0, 5), sign * e[5], sign * e[6], ...e.slice(7), f[0], f[4], (e[0] - f[0]) * both, both];
        rows[a].push(affine(w, 'edge.2', affine(w, 'edge.0', msg).map(silu)).map(silu));
      }
    }
    const nodes = rows.map((v, i) => {
      const [x, y] = this.starts[i];
      return affine(w, 'node.0', [...average(v), ...maximum(v), ...geom, x / 10, y / 20,
        (x - this.center[0]) / 8, (y - this.center[1]) / 12, u, Math.sin(Math.PI * u), Math.cos(Math.PI * u), u * u, n / 10, 1]).map(silu);
    });
    const fleet = average(nodes);
    this.memory = nodes.map((node, i) => {
      const input = norm(w, 'enc.1', affine(w, 'enc.0', [...node, ...fleet])).map(silu);
      return this.kind === 'gru' ? recurrent(w, input, this.memory[i]) : temporal(w, input, this.history[i]);
    });
    const common = average(this.memory), bell = Math.max(0, Math.sin(Math.PI * u));
    const result = this.memory.map((h, i) => {
      const v = affine(w, 'head.2', affine(w, 'head.0', [...h, ...common, ...nodes[i]]).map(silu));
      const rate = .02 + Math.log1p(Math.exp(Math.min(50, v[0])));
      if (t > 0) this.travel[i] += rate;
      const clock = 96 * u + 28 * Math.tanh(v[1]) * bell + 8 * Math.tanh(v[2]) * u;
      const alpha = .85 * sigmoid(v[3]) * bell;
      const x = this.starts[i][0] + (1 - alpha) * clock + alpha * this.travel[i];
      return [Math.max(this.previous?.[i][0] ?? x, x), this.starts[i][1] + Math.min(1, t / 3) * 18 * Math.tanh(v[4])];
    });
    this.previous = result;
    return result;
  }
}
