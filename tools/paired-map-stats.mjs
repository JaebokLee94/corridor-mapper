// Print descriptive statistics for the two fixed 12-seed studies. Node.js, no dependencies.
import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import { mean } from '../drf/statistics.mjs';

function sample(x) {
  const avg = mean(x);
  return { avg, sd: Math.sqrt(x.reduce((s,v) => s + (v-avg)**2, 0) / (x.length-1)) };
}

// Exact two-sided signed-rank test under independent, symmetric zero-centred
// differences. Drop zeros, midrank ties, enumerate all 2^m signs (m <= 12).
function signedRank(x) {
  const d = x.filter(v => v !== 0).sort((a,b) => Math.abs(a)-Math.abs(b));
  const ranks = d.map(v => (1 + d.filter(w => Math.abs(w)<Math.abs(v)).length
    + d.filter(w => Math.abs(w)<=Math.abs(v)).length) / 2);
  const sum = ranks.reduce((a,b) => a+b, 0);
  const plus = ranks.reduce((s,r,i) => d[i]>0 ? s+r : s, 0);
  const W = Math.min(plus, sum-plus);
  let count = 0;
  for (let mask = 0; mask < 2**d.length; mask++) {
    const pos = ranks.reduce((s,r,i) => (mask & (1<<i)) ? s+r : s, 0);
    if (Math.min(pos, sum-pos) <= W) count++;
  }
  return { W, p: count / 2**d.length };
}
assert.deepEqual(signedRank([0, 1, 1, 2]), { W: 0, p: .25 });
assert.deepEqual(signedRank([-1, 1]), { W: 1.5, p: 1 });

// Input is unquoted numeric CSV, one fraction per method. A seed is one
// replicate. Different snapshots or tolerances from it are never pooled.
function summarize(file, firstSeed, settings, times, radii) {
  const [header,...lines] = readFileSync(new URL('../validation/'+file,import.meta.url),'utf8').trim().split(/\r?\n/);
  const keys = header.split(','), methods = keys.filter(k => k.endsWith('_f1'));
  console.log(file, ...methods);
  const rows = lines.map(line => {
    const fields = line.split(',');
    assert.ok(fields.length===keys.length && fields.every(v => v.trim() && Number.isFinite(+v)));
    return Object.fromEntries(keys.map((key,i) => [key,+fields[i]]));
  });
  const noise = keys[1];
  assert.equal(rows.length, settings.length*times.length*radii.length*12);
  const tests = [];
  for (const sd of settings) for (const t of times) for (const r of radii) {
    const group = rows.filter(x => x[noise]===sd && (x.snapshot??100)===t && (x.tolerance_m??.4)===r);
    assert.deepEqual(group.map(x=>x.seed).sort((a,b)=>a-b), Array.from({length:12},(_,i)=>firstSeed+i));
    const values = methods.map(key => {
      assert.ok(group.every(x => x[key]>=0 && x[key]<=1));
      const {avg,sd} = sample(group.map(x => 100*x[key]));
      return avg.toFixed(2)+' ± '+sd.toFixed(2);
    });
    console.log(noise, sd, 't', t, 'tolerance', r, ...values);
    if (t!==100 || r!==.4) continue;
    const d = group.map(x => 100*(x.echospline_f1 - x.wmp_extended_centre_f1));
    const {avg,sd:spread} = sample(d);
    // Pointwise 95% Student t interval for the mean difference (percentage
    // points), exact for independent normal differences. t(11, .975) below.
    const half = 2.200985160082949 * spread / Math.sqrt(d.length);
    tests.push({ [noise]:sd, n:d.length, wins:d.filter(v=>v>0).length, delta:avg,
      lo:avg-half, hi:avg+half, ...signedRank(d) });
  }
  // Two endpoint contrasts per study. Other times and tolerances are descriptive.
  let adjusted = 0;
  tests.sort((a,b)=>a.p-b.p).forEach((row,i) => {
    adjusted = Math.max(adjusted, Math.min(1, row.p*(tests.length-i)));
    console.log(JSON.stringify({...row, pHolm:adjusted}));
  });
}

console.log('Mean ± sample SD (%) in CSV column order. Delta = EchoSpline minus WM-P extended centre spline (pp).');
summarize('paired-wall-map-20261216.csv', 101, [0,.2], [100], [.4]);
summarize('paired-map-420001-420012.csv', 420001, [.4,.8], [25,50,100], [.2,.4,1]);
