// Refine lane heights on the horizontal straight route from complete measured
// inter-vehicle ranges (m), the V1 survey and the native N x 2 poses. Eight
// stress-majorization steps fit the relative formation. Time and space O(N²).
// Mean-centering leaves horizontal travel to the original causal estimator.
export class StraightLanes {
  constructor(n) {
    this.shape = Array.from({length:n}, () => [0,0]);
    this.ranges = Array.from({length:n}, () => Array(n).fill(0));
  }

  step(wire, poses) {
    const n = poses.length, links = wire.slamDirectRanges;
    if (wire.t === 1) this.anchorY = wire.slamAnchorStart?.[1];
    if (!Number.isFinite(this.anchorY) || links?.length !== n*(n-1)/2 ||
        links.some(link => !(link.dHat > 0)) || poses.some(p => !p)) this.incomplete = true;
    if (this.incomplete) return poses;

    const gain = Math.max(.06, 1/wire.t);
    const centre = [0,0];
    for (const [x,y] of poses) { centre[0] += x/n; centre[1] += y/n; }
    for (let i=0;i<n;i++) for (let k=0;k<2;k++) {
      this.shape[i][k] += gain*(poses[i][k]-centre[k]-this.shape[i][k]);
    }
    for (const {i,j,dHat} of links) {
      const d = this.ranges[i-1][j-1];
      this.ranges[i-1][j-1] = this.ranges[j-1][i-1] = d+gain*(dHat-d);
    }

    let q = this.shape;
    for (let iter=0;iter<8;iter++) {
      const old = q;
      q = old.map(([x,y], i) => {
        let sx=0, sy=0;
        for (let j=0;j<n;j++) if (j !== i) {
          const dx=x-old[j][0], dy=y-old[j][1], len=Math.hypot(dx,dy);
          if (len < 1e-7) continue;
          sx += this.ranges[i][j]*dx/len;
          sy += this.ranges[i][j]*dy/len;
        }
        return [.1*this.shape[i][0]+.9*sx/n, .1*this.shape[i][1]+.9*sy/n];
      });
    }
    return poses.map(([x],i) => [x, this.anchorY+(q[i][1]-q[0][1])]);
  }
}
