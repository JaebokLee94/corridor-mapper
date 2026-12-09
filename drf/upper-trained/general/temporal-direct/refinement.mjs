// Upper-wall Direct causal refinements. Inputs are the published N×2 pose and
// the current packet's direct/reflected lengths. No pose after start is surveyed.
const mean = (a) => a.reduce((s, x) => s + x, 0) / a.length;
const center = (p) => {
  const u = [mean(p.map((q) => q[0])), mean(p.map((q) => q[1]))];
  return p.map((q) => [q[0] - u[0], q[1] - u[1]]);
};
const matrix = (n) => Array.from({ length: n }, () => Array(n).fill(0));
const sigmoid = (x) => 1 / (1 + Math.exp(-x)),
  silu = (x) => x * sigmoid(x),
  cut = (x, a, b) => Math.max(a, Math.min(b, x));
function affine(x, w, b) {
  return w.map((row, i) => {
    let s = b[i];
    for (let j = 0; j < x.length; j++) s += row[j] * x[j];
    return s;
  });
}
function read(wire, n, old) {
  const d = matrix(n),
    r = matrix(n),
    obs = matrix(n);
  for (const p of wire.slamDirectRanges) {
    const i = p.i - 1,
      j = p.j - 1;
    d[i][j] = d[j][i] = p.dHat;
  }
  if (old) for (let i = 0; i < n; i++) for (let j = 0; j < n; j++) r[i][j] = old.r[i][j];
  for (const c of wire.configs) {
    const v = c.paths.map((p) => p.dHat).filter((x) => x > 0 && Number.isFinite(x));
    if (v.length) {
      const i = c.i - 1,
        j = c.j - 1;
      r[i][j] = r[j][i] = Math.min(...v);
      obs[i][j] = obs[j][i] = 1;
    }
  }
  // Symmetric pair height from measured lengths. Echoes carried from a previous
  // frame are valid for the motion model; only fresh echoes enter the signature and registration.
  const op = matrix(n);
  for (let i = 0; i < n; i++) for (let j = i + 1; j < n; j++) {
    op[i][j] = op[j][i] = 0.5 * Math.sqrt(Math.max(0, r[i][j] * r[i][j] - d[i][j] ** 2));
  }
  return { d, r, obs, op };
}
// Estimate per-car reflector height from each available measured triangle and align
// the resulting height sequences against earlier values from other vehicles.
class EchoSignature {
  constructor(n) {
    this.n = n;
    this.history = [];
  }
  step(packet, p) {
    const n = this.n,
      { op, obs } = packet,
      o = op.map((row, i) => row.map((h, j) => obs[i][j] ? h : 0));
    const h = o.map((a, i) => {
      const triangles = [];
      for (let j = 0; j < n; j++)
        if (a[j] > 0.12)
          // Each unordered pair contributes two identical heights to the old lower median.
          for (let k = j + 1; k < n; k++)
            if (a[k] > 0.12 && o[j][k] > 0.12)
              triangles.push(Math.min(80, (a[j] * a[k]) / o[j][k]));
      triangles.sort((x, y) => x - y);
      if (triangles.length) return triangles[(triangles.length - 1) >> 1];
      return a.reduce((z, v) => z + v, 0) / Math.max(1, a.filter((v) => v > 0.12).length);
    });
    const old = this.history.at(-1),
      conf = h.map((x, i) => (x > 0 ? 1 : 0.85 * (old?.conf[i] ?? 0)));
    const wall = h.map((x, i) => {
      const v = p[i][1] + x;
      return x > 0 ? (old?.conf[i] > 0 ? 0.38 * v + 0.62 * old.wall[i] : v) : (old?.wall[i] ?? v);
    });
    const lag = (k, key, fallback) =>
      this.history.at(-Math.min(k, this.history.length))?.[key] ?? fallback;
    const p4 = lag(4, 'wall', wall),
      d4 = wall.map((x, i) => x - p4[i]);
    const lags = [2, 5, 9, 15, 24, 35].map((k) => [lag(k, 'wall', wall), lag(k, 'd4', d4)]);
    this.history.push({ wall, d4, conf });
    if (this.history.length > 35) this.history.shift();
    return (i, j) => [
      h[i] / 28,
      h[j] / 28,
      (h[i] - h[j]) / 12,
      conf[i],
      conf[j],
      (wall[i] - wall[j]) / 12,
      d4[i] / 5,
      d4[j] / 5,
      (d4[i] - d4[j]) / 6,
      ...lags.flatMap(([wallLag, diffLag]) => [
        Math.abs(wall[i] - wallLag[j]) / 12,
        Math.abs(d4[i] - diffLag[j]) / 6,
      ]),
    ];
  }
}

// The 57 features on each directed link feed its own 24-state causal GRU.
// Shared node pooling and pair directions yield an additive position correction.
class DirectedLinkObserver {
  constructor(n, weights) {
    this.n = n;
    this.weights = weights;
    this.width = weights.w['gru.weight_hh_l0'][0].length;
    this.h = Array.from({ length: n * n }, () => new Float64Array(this.width));
    this.history = [];
    this.signatures = new EchoSignature(n);
  }
  step(wire, p, packet) {
    const n = this.n,
      t = wire.t - 1,
      w = this.weights,
      W = w.w,
      { d, r, obs, op } = packet;
    const H = this.width,
      signature = this.signatures.step(packet, p);
    const cx = mean(p.map((q) => q[0])),
      cy = mean(p.map((q) => q[1])),
      off = p.map(([x, y]) => [x - cx, y - cy]);
    const s = { p, d, r, cx, cy };
    if (!t) this.start = s;
    const old = (k) => this.history.at(-Math.min(k, this.history.length)) ?? s,
      l1 = old(1),
      l4 = old(4),
      l5 = old(5),
      l16 = old(16);
    const height = op.map((a) => a.reduce((x, y) => x + y, 0) / (n - 1)),
      dm = d.map((a) => a.reduce((x, y) => x + y, 0) / (n - 1));
    const dh = p.map(([x, y], i) => [x - l1.p[i][0], y - l1.p[i][1]]),
      d5 = p.map(([x, y], i) => [(x - l5.p[i][0]) / 5, (y - l5.p[i][1]) / 5]);
    // Features match the frozen fit order: direct/echo history, formation geometry,
    // published motion and the relative time delays of the reflection signature.
    for (let i = 0; i < n; i++)
      for (let j = 0; j < n; j++)
        if (i !== j) {
          const R = r[i][j],
            D = d[i][j],
            rx = p[i][0] - p[j][0],
            ry = p[i][1] - p[j][1];
          const f = [
            +(i === 0),
            +(j === 0),
            n / 10,
            t / 99,
            D / 18,
            (D - l1.d[i][j]) / 2,
            (D - l5.d[i][j]) / 5,
            (D - l16.d[i][j]) / 12,
            (D - this.start.d[i][j]) / 15,
            R / 52,
            obs[i][j],
            (R - l4.r[i][j]) / 10,
            (R - l16.r[i][j]) / 18,
            op[i][j] / 25,
            height[i] / 25,
            height[j] / 25,
            (height[i] - height[j]) / 10,
            (dm[i] - dm[j]) / 10,
            rx / 14,
            ry / 14,
            (Math.sqrt(Math.max(0, D * D - ry * ry)) - Math.abs(rx)) / 10,
            (D - Math.hypot(rx, ry)) / 8,
            dh[i][0],
            dh[j][0],
            dh[i][1],
            dh[j][1],
            d5[i][0],
            d5[j][0],
            d5[i][1],
            d5[j][1],
            off[i][0] / 15,
            off[j][0] / 15,
            off[i][1] / 15,
            off[j][1] / 15,
            (cx - this.start.cx - 0.94 * t) / 12,
            (cy - this.start.cy) / 10,
          ];
          f.push(...signature(i, j));
          const z = f.map((x, k) => cut((cut(x, -6, 6) - w.mu[k]) * w.inv[k], -9, 9));
          const e = affine(z, W['edge.weight'], W['edge.bias']).map(silu),
            h = this.h[i * n + j];
          const a = affine(e, W['gru.weight_ih_l0'], W['gru.bias_ih_l0']),
            b = affine(h, W['gru.weight_hh_l0'], W['gru.bias_hh_l0']);
          this.h[i * n + j] = h.map((prior, k) => {
            const reset = sigmoid(a[k] + b[k]),
              keep = sigmoid(a[k + H] + b[k + H]);
            return prior * keep + (1 - keep) * Math.tanh(a[k + 2 * H] + reset * b[k + 2 * H]);
          });
        }
    const node = p.map((_, i) => {
      const edges = this.h.slice(i * n, (i + 1) * n).filter((_, j) => j !== i);
      const avg = Array.from({ length: H }, (_, k) => mean(edges.map((q) => q[k]))),
        max = avg.map((_, k) => Math.max(...edges.map((q) => q[k])));
      const z = affine(
        [...avg, ...max, ...this.h[i * n]],
        W['node.0.weight'],
        W['node.0.bias'],
      ).map(silu);
      return affine(z, W['node.2.weight'], W['node.2.bias']).map(silu);
    });
    const pool = [
      ...node[0].map((_, k) => mean(node.map((z) => z[k]))),
      ...node[0].map((_, k) => Math.max(...node.map((z) => z[k]))),
    ];
    this.history.push(s);
    if (this.history.length > 16) this.history.shift();
    const result = node.map((q) =>
      affine(
        affine([...q, ...pool], W['output.0.weight'], W['output.0.bias']).map(silu),
        W['output.2.weight'],
        W['output.2.bias'],
      ),
    );
    const gain = sigmoid(mean(result.map((v) => v[2])));
    const direction = this.h.map((q) =>
      affine(
        affine(q, W['direction.0.weight'], W['direction.0.bias']).map(silu),
        W['direction.2.weight'],
        W['direction.2.bias'],
      ).map(Math.tanh),
    );
    return result.map((v, i) =>
      [0, 1].map((k) => {
        let geom = 0;
        for (let j = 0; j < n; j++)
          geom += (0.5 * (direction[i * n + j][k] - direction[j * n + i][k]) * d[i][j]) / n;
        return 20 * Math.tanh(v[k] / 3) + gain * (geom - off[i][k]);
      }),
    );
  }
}
// Classical MDS of measured distances. Symmetric Jacobi sweeps give a 2-D
// chart with arbitrary axis signs. Registration below is sign-invariant.
export function distanceChart(d) {
  const n = d.length,
    a = d.map((row) => row.map((x) => x * x)),
    row = a.map(mean),
    grand = mean(row),
    v = matrix(n);
  for (let i = 0; i < n; i++) {
    v[i][i] = 1;
    for (let j = 0; j < n; j++) a[i][j] = -0.5 * (a[i][j] - row[i] - row[j] + grand);
  }
  for (let sweep = 0; sweep < 14; sweep++) {
    let max = 0;
    for (let i = 0; i < n; i++)
      for (let j = i + 1; j < n; j++) {
        const cross = a[i][j];
        max = Math.max(max, Math.abs(cross));
        if (Math.abs(cross) < 1e-11) continue;
        const ai = a[i][i],
          aj = a[j][j],
          theta = 0.5 * Math.atan2(2 * cross, aj - ai),
          c = Math.cos(theta),
          s = Math.sin(theta);
        for (let k = 0; k < n; k++) {
          if (k !== i && k !== j) {
            const x = a[k][i],
              y = a[k][j];
            a[k][i] = a[i][k] = c * x - s * y;
            a[k][j] = a[j][k] = s * x + c * y;
          }
          const x = v[k][i],
            y = v[k][j];
          v[k][i] = c * x - s * y;
          v[k][j] = s * x + c * y;
        }
        a[i][i] = c * c * ai - 2 * c * s * cross + s * s * aj;
        a[j][j] = s * s * ai + 2 * c * s * cross + c * c * aj;
        a[i][j] = a[j][i] = 0;
      }
    if (max < 1e-9) break;
  }
  const top = Array.from({ length: n }, (_, i) => i)
    .sort((i, j) => a[j][j] - a[i][i])
    .slice(0, 2);
  return v.map((q) => top.map((k) => q[k] * Math.sqrt(Math.max(0, a[k][k]))));
}
export function orthogonalRegistrations(u, to) {
  let a = 0,
    b = 0,
    c = 0,
    d = 0;
  for (let i = 0; i < u.length; i++) {
    a += u[i][0] * to[i][0];
    b += u[i][0] * to[i][1];
    c += u[i][1] * to[i][0];
    d += u[i][1] * to[i][1];
  }
  const fit = (x, y, mirror) => {
    const norm = Math.max(1e-7, Math.hypot(x, y)),
      co = x / norm,
      si = y / norm;
    return u.map(([a, b]) => [a * co + (mirror ? b : -b) * si, a * si + (mirror ? -b : b) * co]);
  };
  return [fit(a + d, b - c, false), fit(a - d, b + c, true)];
}
function registerFrame(u, to, rel, pred, packet) {
  const n = u.length,
    { op, obs } = packet,
    heights = op.map((row, i) => {
      let h = 0,
        count = 0;
      for (let j = 0; j < n; j++)
        if (obs[i][j]) {
          h += row[j];
          count++;
        }
      return count ? h / count : null;
    });
  const measured = heights.filter((v) => v !== null),
    ref = measured.length ? mean(measured) : 0;
  const yh = to.map(
    (p, i) => p[1] + 0.18 * cut(heights[i] === null ? 0 : 1.65 * (ref - heights[i]) - p[1], -7, 7),
  );
  const [a, b] = orthogonalRegistrations(
    u,
    to.map((q, i) => [q[0], yh[i]]),
  );
  const cost = (q) =>
    mean(
      q.map(
        ([x, y], i) =>
          0.24 * ((x - rel[i][0]) ** 2 + (y - rel[i][1]) ** 2) +
          0.23 * ((x - pred[i][0]) ** 2 + (y - pred[i][1]) ** 2) +
          0.06 * (y - yh[i]) ** 2,
      ),
    );
  const w = sigmoid((cost(b) - cost(a)) / 1.6);
  return a.map((p, i) => p.map((v, k) => w * v + (1 - w) * b[i][k]));
}

// Fuse the learned relative pose with the two registered distance charts. Live
// state consists of the current range matrix, short past windows and N² GRU cells.
export class DirectRefinement {
  constructor(vehicles, weights) {
    this.vehicles = vehicles;
    this.observer = new DirectedLinkObserver(vehicles, weights);
  }
  step(wire, published) {
    const n = this.vehicles,
      initial = wire.t === 1;
    if (
      this.disabled ||
      (!this.previous && !initial) ||
      wire.slamDirectRanges?.length !== (n * (n - 1)) / 2 ||
      published?.length !== n ||
      published.some((p) => !p)
    ) {
      // An incomplete frame loses the learned recurrence. Continue with the
      // public estimate, preserving each vehicle's last forward coordinate.
      this.disabled = true;
      if (!this.previous || published?.length !== n) return published;
      this.previous = published.map((point, i) =>
        point && this.previous[i] ? [Math.max(this.previous[i][0], point[0]), point[1]] : point,
      );
      return this.previous;
    }
    this.packet = read(wire, n, this.packet);
    const correction = this.observer.step(wire, published, this.packet);
    let graphPose = published.map((point, i) => point.map((value, k) => value + correction[i][k]));
    if (initial) graphPose[0] = wire.slamAnchorStart.slice();
    if (this.previousGraphPose)
      graphPose = graphPose.map(([x, y], i) => [
        Math.max(x, this.previousGraphPose[i][0] + 0.0001),
        y,
      ]);
    this.previousGraphPose = graphPose;
    const relative = center(graphPose);
    const forecast = this.relative
      ? this.relative.map((point, i) =>
          point.map((value, k) => value + this.relativeVelocity[i][k]),
        )
      : relative;
    const target = relative.map((point, i) =>
      point.map((value, k) => 0.45 * value + 0.55 * forecast[i][k]),
    );
    this.chart = distanceChart(this.packet.d);
    const registered = registerFrame(
      this.chart,
      target,
      relative,
      forecast,
      this.packet,
    );
    let output = graphPose.map((point, i) =>
      point.map((value, k) => value + 0.55 * (registered[i][k] - relative[i][k])),
    );
    if (initial) output[0] = wire.slamAnchorStart.slice();
    if (this.previous)
      output = output.map(([x, y], i) => [Math.max(x, this.previous[i][0] + 0.0001), y]);
    const updated = center(output);
    this.relativeVelocity = this.relative
      ? updated.map((point, i) =>
          point.map(
            (value, k) => 0.55 * this.relativeVelocity[i][k] + 0.45 * (value - this.relative[i][k]),
          ),
        )
      : updated.map(() => [0, 0]);
    this.relative = updated;
    this.previous = output;
    return output;
  }
}
