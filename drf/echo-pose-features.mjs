// Each directed edge carries seven relative survey coordinates and 17 causal
// echo features. Quantiles use the unordered reflected ranges of the current
// pair. Three exponential windows summarise each quantile's past motion.
export class EchoFeatures {
  constructor(starts) {
    this.starts = starts.map(p => p.slice());
    this.count = starts.length;
    this.centre = [0, 1].map(k => starts.reduce((sum, p) => sum + p[k], 0) / starts.length);
    this.histories = new Map();
  }

  step(links) {
    const n = this.count;
    const features = new Float32Array(n * n * 24);
    for (const {i, j, paths} of links) {
      if (i === j) continue;
      const a = Math.min(i, j), b = Math.max(i, j), pair = a * n + b;
      const ranges = paths.map(p => p.dHat).filter(v => Number.isFinite(v) && v > 0).sort((x, y) => x - y);
      const obs = ranges.length
        ? [ranges[0], ranges[Math.floor((ranges.length - 1) / 2)], ranges.at(-1)]
        : null;
      let h = this.histories.get(pair);
      if (!h && obs) {
        h = {initial: obs.slice(), fast: obs.slice(), slow: obs.slice(), long: obs.slice(), last: obs.slice()};
        this.histories.set(pair, h);
      }
      const common = [Math.min(ranges.length, 10) / 5, Number(Boolean(h))];
      for (let k = 0; k < 3; k++) {
        const z = obs?.[k] ?? h?.last[k] ?? 0;
        if (obs) {
          h.fast[k] += .45 * (z - h.fast[k]);
          h.slow[k] += .13 * (z - h.slow[k]);
          h.long[k] += .035 * (z - h.long[k]);
          h.last[k] = z;
        }
        common.push((h?.initial[k] ?? 0) / 45,
          ((h?.fast[k] ?? 0) - (h?.initial[k] ?? 0)) / 15,
          ((h?.fast[k] ?? 0) - (h?.slow[k] ?? 0)) / 3,
          ((h?.slow[k] ?? 0) - (h?.long[k] ?? 0)) / 7,
          (z - (h?.fast[k] ?? 0)) / 3);
      }

      for (const [v, w] of [[a, b], [b, a]]) {
        const p = this.starts[v], q = this.starts[w];
        const dx = p[0] - q[0], dy = p[1] - q[1];
        const row = [dx / 15, dy / 8, Math.hypot(dx, dy) / 20,
          (p[0] - this.centre[0]) / 15, (p[1] - this.centre[1]) / 8,
          (q[0] - this.centre[0]) / 15, (q[1] - this.centre[1]) / 8, ...common];
        features.set(row.map(value => Math.min(8, Math.max(-8, value))), (v * n + w) * 24);
      }
    }
    return features;
  }
}
