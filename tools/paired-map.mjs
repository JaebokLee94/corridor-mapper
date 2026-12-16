// CPU-only comparison. Seeds fixed before scoring, historical training overlap unknown.
import assert from 'node:assert/strict';
import { simulatorPageSettings } from '../drf/experiment-settings.mjs';
import { generateScenario } from '../drf/scenario.mjs';
import { estimateFinalMaps } from '../drf/echo-comparison.mjs';
import { createPSPTEvaluator, createWallEvaluationReference } from '../drf/pspt-evaluate.mjs';
import { clipWallPath } from '../drf/wall-extent.mjs';
import { centreSpline } from '../drf/centre-spline.mjs';
import { confirmedExtensions } from '../drf/checked-centre.mjs';

// One [100 snapshots × 45 pairs] sequence per scene. Replay 1..t in order for
// each requested map. No interpolation of scores, fitting on later data or GPU.
export async function replay(seed, sigmaD, report) {
  const scene = { seed, vehicles: 10, snapshots: 100, wallSide: 'upper', route: 'free',
    speedProfile: 'variable', roughness: 0, lambda0: 0, resolution: 0.6, sigmaP: 0, sigmaD,
    splineInitializer: 'spatial-tangent-20261204', computeDevice: 'cpu' };
  const input = simulatorPageSettings({ ...scene, rightMethod: 'wmp' });
  const gatInput = simulatorPageSettings({ ...scene, rightMethod: 'gat' });
  const data = await generateScenario(input);
  assert.equal(data.wire.length, 100);
  assert.ok(data.wire.every(w => w.configs.length === 45));
  for (const t of [25, 50, 100]) {
    const prefix = data.wire.slice(0, t);
    const { echoSpline, guarded } = await estimateFinalMaps(input, data.domain, prefix);
    const gat = await estimateFinalMaps(gatInput, data.domain, prefix);
    assert.deepEqual(echoSpline.curves, gat.echoSpline.curves);
    report(data, t, [echoSpline, guarded, gat.guarded]);
  }
}

const tolerances = [0.2, 0.4, 1];

// Raw polylines are sampled uniformly in arc length (≤ 5 cm). The checked
// centre spline already has dense samples and retains its own vertices.
function sample(line) {
  if (line.length < 2) return line;
  const s = [0];
  for (let i = 1; i < line.length; i++)
    s.push(s[i-1] + Math.hypot(line[i][0]-line[i-1][0], line[i][1]-line[i-1][1]));
  const n = Math.ceil(s.at(-1) / .05);
  if (!n) return [line[0]];
  let j = 0;
  return Array.from({length: n+1}, (_, i) => {
    const x = i === n ? s.at(-1) : i * (s.at(-1)/n);
    while (j < line.length-2 && s[j+1] < x) j++;
    const u = s[j+1] > s[j] ? (x-s[j])/(s[j+1]-s[j]) : 0;
    return line[j].map((a, k) => a + u * (line[j+1][k]-a));
  });
}

// Independently re-score a *fixed* map at each tolerance. G wall samples and M
// map vertices take O(GM) time, O(G+M) memory without a pairwise distance matrix.
function sensitivity(map, {gt, range}) {
  let lines = map.curves;
  let dense = false;
  if (!lines) {
    const { candidates, bridges, extendedBridges, checkedChains = [] } = map;
    const extra = confirmedExtensions(bridges, extendedBridges).concat(checkedChains);
    const { ends, links } = centreSpline(candidates, bridges, extra);
    lines = ends.concat(links.map(link => link.points));
    dense = links.length > 0;
  }
  const nearest = new Float64Array(gt.length).fill(Infinity);
  const off = tolerances.map(() => 0);
  let length = 0;
  for (const line of lines) for (const part of clipWallPath(line, range)) {
    const points = dense ? part : sample(part);
    for (let i = 0; i < points.length; i++) {
      const [x,y] = points[i], [a,b] = points[i-1] ?? points[i];
      const mx = (a+x)/2, my = (b+y)/2, ds = Math.hypot(x-a,y-b);
      let closest = Infinity;
      for (let j = 0; j < gt.length; j++) {
        const q = gt[j];
        nearest[j] = Math.min(nearest[j], (q.x-x)**2 + (q.y-y)**2);
        closest = Math.min(closest, (q.x-mx)**2 + (q.y-my)**2);
      }
      length += ds;
      tolerances.forEach((r, k) => { if (closest > r*r) off[k] += ds; });
    }
  }
  return tolerances.map((r,k) => {
    const p = length ? Math.max(0, 1 - off[k]/length) : 0;
    const recall = nearest.reduce((sum,d) => sum + Number(d <= r*r), 0)/gt.length;
    return p + recall ? 2*p*recall/(p+recall) : 0;
  });
}

export const header = 'seed,range_sd_m,snapshot,tolerance_m,echospline_f1,wmp_extended_centre_f1,gat_gpr_f1';
export function rows(data, t, maps) {
  const ref = createWallEvaluationReference(data);
  const scores = maps.map((map,i) => {
    const result = createPSPTEvaluator(data, undefined, ref).step({ ...map, t }, null,
      map.bridges, map.extendedBridges, map.checkedChains);
    const f1 = result.interpolation[i === 1 ? 'checked' : 'rawMap'].mapF1;
    const values = sensitivity(map, ref);
    // Accumulating lengths across pieces in a different order can round the last bits.
    assert.ok(Number.isFinite(f1) && Math.abs(values[1]-f1) < 1e-10);
    assert.ok(values[0] <= values[1] && values[1] <= values[2]);
    values[1] = f1;
    return values;
  });
  return tolerances.map((r,k) => [data.input.seed, data.input.sigmaD, t, r, ...scores.map(s => s[k])].join(','));
}

{
  // Straight parallel walls 0.3 m apart fall on opposite sides of the first
  // two scoring tolerances. An empty estimate covers no part of the wall.
  const flat = { gt: Array.from({length:21}, (_,i) => ({x:i/20,y:0})), range:[0,1] };
  assert.deepEqual(sensitivity({curves:[[[0,.3],[1,.3]]]}, flat), [0,1,1]);
  assert.deepEqual(sensitivity({curves:[]}, flat), [0,0,0]);
}

if (import.meta.main) {
  console.log(header);
  for (let seed = 420001; seed <= 420012; seed++) for (const sigmaD of [.4, .8])
    await replay(seed, sigmaD, (data,t,maps) => console.log(rows(data,t,maps).join('\n')));
}
