// Frozen H200 fit on 48 seeds with 16 separate development seeds (3 and 10 vehicles).
// At time t use the native N x 2 pose estimate, the V1 start (once), and the
// current measured echo/direct graph. Never feed corrected output back into the native GRUs.
import weights from './direct-refit-weights.mjs';

const zeros = n => Array(n).fill(0);
const matrix = n => Array.from({length:n}, () => zeros(n));
const mean = rows => rows[0].map((_, k) => rows.reduce((sum, row) => sum + row[k], 0) / rows.length);
const clip = (x, low, high) => Math.max(low, Math.min(high, x));
const silu = x => x / (1 + Math.exp(-x));

function affine(weight, bias, input) {
  return weights[weight].map((row, i) => {
    let value = weights[bias][i];
    for (let k = 0; k < input.length; k++) value += row[k] * input[k];
    return value;
  });
}

function block(name, input) {
  const h = affine(name+'.0.weight', name+'.0.bias', input).map(silu);
  return affine(name+'.2.weight', name+'.2.bias', h);
}

function gru(input, state) {
  const x = affine('gru.weight_ih_l0', 'gru.bias_ih_l0', input);
  const z = affine('gru.weight_hh_l0', 'gru.bias_hh_l0', state);
  const h = state.length;
  return state.map((old, i) => {
    const reset = 1 / (1 + Math.exp(-x[i] - z[i]));
    const update = 1 / (1 + Math.exp(-x[i+h] - z[i+h]));
    return old * update + (1-update) * Math.tanh(x[i+2*h] + reset*z[i+2*h]);
  });
}

// Solve the regularized normal equations for sums of log wall heights implied by
// squared bistatic and direct ranges. The 0.05 diagonal prior keeps the system SPD.
function solveHeights(last, ever, distances) {
  const n = last.length, a = ever.map(row => row.slice()), b = zeros(n);
  for (let i = 0; i < n; i++) {
    a[i][i] = a[i].reduce((sum, value) => sum+value, 0) + .05;
    b[i] = .05 * Math.log(10);
    for (let j = 0; j < n; j++) if (ever[i][j]) {
      b[i] += Math.log(Math.max(.04, (last[i][j]**2 - distances[i][j]**2) / 4));
    }
  }
  const lower = matrix(n), y = zeros(n), x = zeros(n);
  for (let i = 0; i < n; i++) {
    for (let j = 0; j <= i; j++) {
      let value = a[i][j];
      for (let k = 0; k < j; k++) value -= lower[i][k] * lower[j][k];
      lower[i][j] = i === j ? Math.sqrt(value) : value / lower[j][j];
    }
    let value = b[i];
    for (let k = 0; k < i; k++) value -= lower[i][k] * y[k];
    y[i] = value / lower[i][i];
  }
  for (let i = n-1; i >= 0; i--) {
    let value = y[i];
    for (let k = i+1; k < n; k++) value -= lower[k][i] * x[k];
    x[i] = value / lower[i][i];
  }
  return x.map(value => Math.exp(clip(value, -1, 4.7)));
}

function projectEdges(poses, distances) {
  let p = poses;
  for (let round = 0; round < 3; round++) {
    p = p.map(([x,y], i) => {
      let dx = 0, dy = 0;
      for (let j = 0; j < p.length; j++) if (distances[i][j] > 0) {
        const vx = x-p[j][0], vy = y-p[j][1], length = Math.sqrt(Math.max(1e-5, vx*vx+vy*vy));
        const weight = (distances[i][j]-length) / (length+.01);
        dx += weight * vx;
        dy += weight * vy;
      }
      return [x + .35*dx/(p.length-1), y + .35*dy/(p.length-1)];
    });
  }
  return p;
}

export class DirectPoseCorrection {
  constructor(n, route) {
    this.n = n;
    this.straight = route === 'straight';
    this.route = ['upper','random','straight'].map(key => Number(key === route));
    this.sumY = zeros(n);
    this.last = matrix(n);
    this.ever = matrix(n);
    this.hidden = Array.from({length:n}, () => zeros(48));
  }

  // N^2 measured edges, N hidden states of width 48, one N^3 Cholesky solve.
  curvedPoses(wire, base, distances) {
    const n = this.n, t = wire.t-1, observed = matrix(n), spread = matrix(n);
    const previousEcho = this.last.map(row => row.slice());
    for (const {i:oneI, j:oneJ, paths} of wire.configs) {
      if (!paths.length) continue;
      const i = oneI-1, j = oneJ-1, values = paths.map(path => path.dHat);
      const low = Math.min(...values);
      this.last[i][j] = this.last[j][i] = low;
      this.ever[i][j] = this.ever[j][i] = observed[i][j] = observed[j][i] = 1;
      spread[i][j] = spread[j][i] = Math.min(80, Math.max(...values)-low);
    }
    const heights = solveHeights(this.last, this.ever, distances);
    if (t === 0) {
      this.startDistance = distances;
      this.startEcho = this.last.map(row => row.slice());
      this.startHeight = heights;
      this.startBase = base;
    }
    const centre = mean(base), [ax,ay] = this.anchor;
    const h = base.map(([x,y], i) => {
      const feature = [
        t/99, Math.sin(Math.PI*t/99), +(i===0), heights[i]/25, (heights[i]-this.startHeight[i])/10,
        (heights[i]-heights[0])/10, (heights[i]-this.startHeight[0])/10, observed[i].reduce((s,v)=>s+v,0)/(n-1),
        (x-ax-.94*t)/8, (y-ay)/8, (this.startBase[i][0]-ax)/7, (this.startBase[i][1]-ay)/7,
        (x-base[0][0])/8, (y-base[0][1])/8, (x-centre[0])/8, (y-centre[1])/8,
        t ? (x-this.previousBase[i][0])/1.5 : 0, t ? (y-this.previousBase[i][1])/1.5 : 0, ax/6, ay/20, ...this.route
      ];
      const pool = zeros(24);
      let anchorEdge = zeros(24);
      for (let j = 0; j < n; j++) if (i !== j) {
        const edge = block('edge', [
          this.last[i][j]/50, observed[i][j], this.ever[i][j], spread[i][j]/25,
          (this.last[i][j]-this.startEcho[i][j])/30, clip(this.last[i][j]-previousEcho[i][j], -5, 5)/5,
          distances[i][j]/15, 1, (distances[i][j]-this.startDistance[i][j])/15
        ]).map(silu);
        if (j===0) anchorEdge = edge;
        for (let k = 0; k < pool.length; k++) pool[k] += edge[k]/(n-1);
      }
      return block('enc', [...feature,...pool,...anchorEdge]).map(silu);
    });
    const fleet = mean(h);
    this.hidden = this.hidden.map((state,i) => gru([...h[i],...fleet], state));
    const context = mean(this.hidden);
    this.previousBase = base;
    return base.map((pose,i) => {
      const delta = block('head', [...h[i],...this.hidden[i],...context]);
      return pose.map((value,k) => value+3*delta[k]);
    });
  }

  step(wire, native) {
    const n = this.n;
    if (wire.t === 1) this.anchor = wire.slamAnchorStart?.slice();
    // The fit assumes a complete history of measured direct edges. Use the
    // native sparse-graph estimate after any gap, including late registration.
    // Inferred missing edges must never enter the measured-edge channels.
    if (!this.anchor || wire.slamDirectRanges?.length !== n*(n-1)/2) this.incomplete = true;
    let poses = native;
    if (!this.incomplete) {
      const distances = matrix(n);
      for (const {i,j,dHat} of wire.slamDirectRanges) distances[i-1][j-1] = distances[j-1][i-1] = dHat;
      poses = projectEdges(this.straight ? native : this.curvedPoses(wire, native, distances), distances);
      if (this.straight) poses = poses.map(([x,y],i) => {
        this.sumY[i] += y;
        return [x, i ? this.sumY[i]/wire.t : this.anchor[1]];
      });
      if (wire.t===1) poses[0] = this.anchor.slice();
    }
    if (this.previous) poses = poses.map(([x,y],i) => [Math.max(this.previous[i][0]+.01, x), y]);
    this.previous = poses;
    return poses;
  }
}
