import model from './models/slam-spatial.mjs';
import {spatialInitializer} from './echospline-spatial.mjs?v=20261204-derived';

export function usesKnownWallReadout(initializer, spacing, support, sigmaP, sigmaD) {
  return initializer === spatialInitializer && spacing === 2 && support == null
    && sigmaP >= 0 && sigmaP <= .3 && sigmaD === .4;
}

// Per-bin prefix sums for a 0.2 m grid. A query pools evidence within ±radius
// samples, using only the matches and contacts already available to this fit.
function pooling(bins) {
  const sums = [bins[0].map(() => 0)];
  for (const row of bins) sums.push(row.map((value, j) => value + sums.at(-1)[j]));
  return (sample, radius) => sums[Math.min(bins.length, sample + radius + 1)]
    .map((v, j) => v - sums[Math.max(0, sample - radius)][j]);
}

// Input: current spline, T-prefix echo count, fleet size, position SD in m.
// Output: one 21-descriptor row per x sample. O(samples + matches + contacts)
// before evaluation of the 90 fixed-depth trees, O(samples) temporary storage.
function describe(fit, rangeCount, fleet, sigmaP) {
  const {x, heights, near, prior, sign} = fit, n = x.length;
  const matches = Array.from({length:n}, () => [0,0,0,0]);
  const contacts = Array.from({length:n}, () => [0,0]);
  const bin = value => Math.max(0, Math.min(n-1, Math.round((value-x[0])/.2)));
  for (const m of fit.matches) {
    const group = matches[bin(m.x)];
    group[0]++;
    group[1] += m.e * sign;
    group[2] += Math.abs(m.e);
    group[3] += m.e * (Number.isFinite(m.g) ? m.g : 0);
  }
  for (const [px,py] of fit.points) {
    const k = bin(px);
    contacts[k][0]++;
    contacts[k][1] += (py-heights[k]) * sign;
  }
  const match = pooling(matches), contact = pooling(contacts);
  return Array.from(x, (_, k) => {
    const hi = step => heights[Math.min(n-1,k+step)];
    const lo = step => heights[Math.max(0,k-step)];
    const m = match(k,5), w = match(k,20), p = contact(k,5);
    const mc = Math.max(1,m[0]), wc = Math.max(1,w[0]);
    return [sign*(hi(5)-lo(5))/2, sign*(hi(5)-2*heights[k]+lo(5)),
      sign*(hi(20)-lo(20))/8, sign*(hi(20)-2*heights[k]+lo(20)),
      sign*(heights[k]-prior[k]), sign, Math.min(20,near[k]), fit.support??8,
      Math.log1p(m[0]), m[1]/mc, m[2]/mc, m[3]/mc, Math.log1p(w[0]), w[1]/wc, w[2]/wc, w[3]/wc,
      Math.log1p(p[0]), p[1]/Math.max(1,p[0]), fit.matches.length/Math.max(1,rangeCount), fleet, sigmaP];
  });
}

function residual(features) {
  let height = model.base;
  for (const tree of model.trees) {
    let branch = tree[0];
    while (branch[0] >= 0) {
      const [feature,threshold,left,right] = branch;
      branch = tree[features[feature] <= threshold ? left : right];
    }
    height += branch[1];
  }
  return height;
}

// Correct the selected wall in its sign-normalized vertical coordinate (m).
// A 2 m contact neighbourhood and one-half residual were selected on dev seeds.
export function knownWallCurves(estimate, fleet, sigmaP) {
  const {fit,rangeCount} = estimate;
  if (!fit) return estimate.curves;
  const rows = describe(fit,rangeCount,fleet,sigmaP), curves = [];
  let run = [];
  for (let j = 0; j < fit.x.length; j++) {
    if (fit.near[j] <= 2) {
      run.push([fit.x[j],fit.heights[j]+.5*fit.sign*residual(rows[j])]);
    } else {
      if (run.length>=2) curves.push(run);
      run=[];
    }
  }
  if (run.length>=2) curves.push(run);
  return curves;
}
