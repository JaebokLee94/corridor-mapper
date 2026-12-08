// Input is one list of reflected distances in metres per pair, in upper-triangular vehicle order.
// Output contains [N(N-1)/2, 21] edge features and 25 fleet features. A local plane is tested at 41 angles.
// Finite differences use up to sixteen earlier frames, so streaming storage stays bounded as the trip grows.
const clip = (x, lo, hi) => Math.max(lo, Math.min(hi, x));
export class EchoFeatures {
  constructor(starts) {
    const n = starts.length,
      c = [0, 0];
    for (const [x, y] of starts) {
      c[0] += x / n;
      c[1] += y / n;
    }
    this.pairs = [];
    for (let i = 0; i < n; i++)
      for (let j = i + 1; j < n; j++) {
        const a = starts[i],
          b = starts[j];
        this.pairs.push([
          a[0] - b[0],
          a[1] - b[1],
          (a[0] + b[0]) / 2 - c[0],
          (a[1] + b[1]) / 2 - c[1],
        ]);
      }
    this.history = [];
    this.normal = Array.from({ length: 41 }, (_, k) => [
      Math.sin(-1.34 + (2.68 * k) / 40),
      Math.cos(-1.34 + (2.68 * k) / 40),
    ]);
  }
  step(packet) {
    const E = packet.length,
      t = this.history.length;
    const r = packet.map((values) => {
      const z = values.filter((v) => Number.isFinite(v) && v > 0).sort((a, b) => a - b);
      return z.length ? [z[0], z[Math.floor(z.length / 2)], z.at(-1), z.length] : [0, 0, 0, 0];
    });
    const perp = Array.from({ length: E }, () => new Float64Array(41));
    const err = this.normal.map(([nx, ny], k) => {
      let n = 0,
        sy = 0,
        ss = 0;
      for (let j = 0; j < E; j++) {
        const [dx, dy, mx, my] = this.pairs[j],
          rho = r[j][0],
          tangent = dx * ny - dy * nx,
          p = Math.sqrt(Math.max(1e-4, rho * rho - tangent * tangent));
        perp[j][k] = p;
        if (rho > Math.abs(tangent)) {
          const v = mx * nx + my * ny + p * 0.5;
          n++;
          sy += v;
          ss += v * v;
        }
      }
      n = Math.max(1, n);
      return (
        Math.sqrt(Math.max(0, ss / n - (sy / n) ** 2)) + (Math.max(0, E * 0.4 - n) * 4) / E
      );
    });
    const best = Math.min(...err),
      z = err.map((x) => Math.exp(-Math.min(35, (x - best) / 0.18))),
      sum = z.reduce((a, b) => a + b, 0);
    z.forEach((_, i) => (z[i] /= sum));
    let nx = 0,
      ny = 0,
      n2 = 0;
    for (let k = 0; k < 41; k++) {
      let [x, y] = this.normal[k];
      nx += z[k] * x;
      ny += z[k] * y;
      n2 += z[k] * x * x;
    }
    const jac = [],
      edge = r.map(([rho, median, max, count], j) => {
        const [dx, dy, x, y] = this.pairs[j];
        let p = 0,
          g = 0;
        for (let k = 0; k < 41; k++) {
          p += perp[j][k] * z[k];
          g += (-2 * this.normal[k][0] * perp[j][k] * z[k]) / Math.max(1, rho);
        }
        jac.push(clip(g, -2, 2));
        return [
          rho / 40,
          clip(median - rho, 0, 40) / 15,
          clip(max - rho, 0, 70) / 25,
          Math.log1p(count) / 2,
          +(rho > 0),
          dx / 7,
          dy / 12,
          x / 6,
          y / 9,
          jac[j],
          p / 40,
        ];
      });
    const geom = [
      nx,
      ny,
      Math.sqrt(Math.max(0, n2 - nx * nx)),
      best / 3,
      r.filter((x) => x[0] > 0).length / E,
    ];
    const frame = { r, jac, edge };
    this.history.push(frame);
    for (const lag of [1, 2, 4, 8, 16]) {
      const k = Math.max(0, t - lag),
        prev = this.history[k];
      let num = 0,
        den = 0,
        nr = 0,
        rateSum = 0,
        nuse = 0,
        changes = 0;
      for (let j = 0; j < E; j++) {
        const ready = !!(r[j][0] && prev.r[j][0]),
          rate = (r[j][0] - prev.r[j][0]) / Math.max(1, t - k);
        edge[j].push(ready ? clip(rate, -6, 6) : 0, +ready);
        if (ready) {
          nuse++;
          rateSum += Math.min(4, Math.abs(rate));
          if (Math.abs(rate) < 2.8) {
            const s = 0.5 * (jac[j] + prev.jac[j]);
            num += s * rate;
            den += s * s;
            nr++;
          }
        }
        changes += +(r[j][3] !== prev.r[j][3]);
      }
      geom.push(
        clip(num / (den + 0.12), -2, 4),
        den / Math.max(nr, 1),
        rateSum / Math.max(1, nuse),
        changes / E,
      );
    }
    for (const row of edge) for (let j = 0; j < row.length; j++) row[j] = clip(row[j], -8, 8);
    // The formation uses rates at lags 1, 2, 4, 8 and 16.
    if (this.history.length > 16) this.history.shift();
    return { edge, geom };
  }
}
