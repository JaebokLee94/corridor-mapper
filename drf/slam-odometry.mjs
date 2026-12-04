// Causal displacement filter calibrated by paired trajectory MSE. Input sigmaP is the
// single-reading position noise SD (m), moves[V][2] are measured displacements
// from the first reading in shared axes. Retain O(LV) coordinates and take O(LV)
// work per update. No motion model specific to a route or vehicle ID is used.
export class SlamOdometry {
  constructor(sigmaP = 0) {
    if (!(Number.isFinite(sigmaP) && sigmaP >= 0)) throw new RangeError('Invalid SLAM position noise');
    this.window = Math.max(1, Math.min(32, Math.round(10 * sigmaP ** 0.375)));
    this.first = [];
    this.recent = [];
  }

  step(moves) {
    if (this.window <= 2) return moves;
    const sample = moves.map(p => p.slice());
    if (this.first.length < this.window) this.first.push(sample);
    this.recent.push(sample);
    if (this.recent.length > this.window) this.recent.shift();
    const n = this.recent.length;
    if (n <= 2) return moves;
    // The displacement is the difference of two least-squares line endpoints.
    // Reversing the initial window estimates the start, cancelling its shared
    // measurement offset. At time t both windows contain only inputs from 1..t.
    const centre = (n - 1) / 2, variance = (n*n - 1) / 12;
    const result = moves.map(() => [0, 0]);
    for (let j = 0; j < n; j++) {
      const w = (1 + centre * (j - centre) / variance) / n;
      const end = this.recent[j], start = this.first[n - 1 - j];
      for (let i = 0; i < moves.length; i++) {
        result[i][0] += w * (end[i][0] - start[i][0]);
        result[i][1] += w * (end[i][1] - start[i][1]);
      }
    }
    return result;
  }
}
