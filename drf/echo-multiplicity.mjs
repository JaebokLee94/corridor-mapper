// Count echo-bearing pair packets in the received prefix. Two independent range
// errors have difference variance 2 sigmaD². Cost is O(new ranges), O(1) state.
export class EchoMultiplicity {
  constructor(sigmaD = .4) {
    this.separation = 3 * Math.SQRT2 * sigmaD;
    this.heard = 0;
    this.resolved = 0;
  }

  addRanges(a, b, ranges) {
    const focal = Math.hypot(b[0] - a[0], b[1] - a[1]);
    let lo = Infinity, hi = -Infinity;
    for (const range of ranges) {
      if (range <= focal || !Number.isFinite(range)) continue;
      lo = Math.min(lo, range);
      hi = Math.max(hi, range);
      if (hi - lo > this.separation) break;
    }
    if (hi >= lo) this.heard++;
    if (hi - lo > this.separation) this.resolved++;
  }

  observe(wire) {
    for (const config of wire.configs)
      this.addRanges(config.pHat_i, config.pHat_j, config.paths.map(path => path.dHat));
  }

  get multiple() {
    return this.resolved * 2 > this.heard;
  }
}

export function needsMultiscaleRecovery(observations,sigmaD) {
  const count=new EchoMultiplicity(sigmaD);
  for(const {a,b,rs} of observations)count.addRanges(a,b,rs);
  return count.multiple;
}
