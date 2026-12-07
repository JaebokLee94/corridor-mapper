import test from 'node:test';
import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import {createUpperTrained} from '../../drf/upper-trained/index.mjs';
import {createPSPTEvaluator} from '../../drf/pspt-evaluate.mjs';
import {fixture, truth} from './fixtures/upper-trained-packets.mjs';

// Generated from the independently frozen H200 research ESM on an analytic
// reflection. Compare published world poses (m) and the evaluator's .4 m F1.
const reference = JSON.parse(readFileSync(new URL('./fixtures/upper-trained-reference.json', import.meta.url)));
for (const vehicles of [3, 10]) for (const direct of [false, true]) {
  test(`upper trained reproduces frozen ${vehicles}-vehicle ${direct ? 'Direct' : 'No Direct'} trajectories and maps`, async () => {
    const estimator = await createUpperTrained({vehicles, direct, finalT: 100});
    const evaluator = createPSPTEvaluator(truth(vehicles));
    const expected = reference.filter(r => r.direct === direct && r.vehicles === vehicles);
    for (let t = 1; t <= 100; t++) {
      const packet = fixture(vehicles, direct, t);
      for (const field of direct ? ['slamKnownStarts', 'truth'] : ['slamDirectRanges', 'slamAnchorHeadingRad', 'truth']) {
        Object.defineProperty(packet, field, {get() { throw Error('Unexpected receiver field ' + field); }});
      }
      for (const pair of packet.configs) {
        Object.defineProperty(pair, 'pHat_i', {get() { throw Error('Unexpected odometry'); }});
      }
      const frame = estimator.step(packet);
      assert.equal(frame.t, t);
      assert.equal(frame.curveMethod, direct ? 'spline-slam-range' : 'spline-slam');
      assert.equal(frame.posePopulation, 'all');
      assert.deepEqual(frame.anchorWorld, [8, -4]);
      assert.equal(frame.mapUpdated, t === 1 || t === 100 || (t >= 5 && (t - 5) % 8 === 0));
      if (direct) assert(!Object.hasOwn(frame, 'knownStartsWorld'));
      else assert.deepEqual(frame.knownStartsWorld, fixture(vehicles, false, 1).slamKnownStarts);
      const ref = expected.find(r => r.t === t);
      if (ref) {
        for (let i = 0; i < vehicles; i++) for (let k = 0; k < 2; k++) {
          assert(Math.abs(frame.estimatedPoses[i][k] - ref.positions[i][k]) < 1e-6);
        }
        const score = evaluator.step(frame, {diagnostics: {}}).interpolation.rawMap.mapF1;
        assert(Math.abs(score - ref.mapF1) < 1e-6);
      }
    }
  });
}

test('upper trained validates the survey before advancing and fits short final snapshots', async () => {
  await assert.rejects(createUpperTrained({vehicles: 5, direct: false}), /3 or 10/);
  await assert.rejects(createUpperTrained({vehicles: 3, direct: true, finalT: 101}), /100/);
  for (const direct of [false, true]) {
    const estimator = await createUpperTrained({vehicles: 3, direct, finalT: 2});
    const first = fixture(3, direct, 1);
    assert.throws(() => estimator.step({...first, t: 2}), /consecutive/);
    if (direct) assert.throws(() => estimator.step({...first, slamAnchorHeadingRad: undefined}), /heading/);
    else assert.throws(() => estimator.step({...first, slamKnownStarts: [[0, 0]]}), /surveyed/);
    const duplicate = {...first, configs: [...first.configs, first.configs[0]]};
    assert.throws(() => estimator.step(duplicate), /repeated/);
    estimator.step(first);
    assert.throws(() => estimator.step({...first, t: 2}), /survey/);
    assert.equal(estimator.step(fixture(3, direct, 2)).mapUpdated, true);
    assert.throws(() => estimator.step(fixture(3, direct, 3)), /horizon/);
  }
});

test('a collinear Direct reference gives the same reflection for either rounding direction', async () => {
  const {DirectFeatures} = await import('../../drf/upper-trained/direct/features.mjs');
  const packet = (t, positions) => ({
    t, configs: [], slamDirectRanges: [[0, 1], [0, 2], [1, 2]].map(([i, j]) => ({
      i: i + 1, j: j + 1, dHat: Math.hypot(positions[i][0] - positions[j][0], positions[i][1] - positions[j][1]),
    })),
  });
  function signedAreaAfterRoundoff(epsilon) {
    const feature = new DirectFeatures(3, [0, 0], 0);
    const initial = feature.step(packet(1, [[0, 0], [4, 0], [2, 0]])).q;
    // Only perturb the last registered state, modelling numerical roundoff in a
    // world rotation. The second packet is byte-for-byte identical for both signs.
    initial[2][1] += epsilon;
    const points = feature.step(packet(2, [[0, 0], [4, 0], [1, 2]])).q;
    const [[ax, ay], [bx, by], [cx, cy]] = points;
    const twiceArea = (bx - ax) * (cy - ay) - (by - ay) * (cx - ax);
    assert(Math.abs(Math.abs(twiceArea) - 8) < 1e-9);
    return Math.sign(twiceArea);
  }
  assert.equal(signedAreaAfterRoundoff(-1e-15), signedAreaAfterRoundoff(1e-15));
  assert.notEqual(signedAreaAfterRoundoff(-.2), signedAreaAfterRoundoff(.2));
});

test('forward receivers use only their allowed sensors and preserve position estimates on a truncated run', async () => {
  for (const direct of [true,false]) for (const vehicles of [3,10]) {
    const full=await createUpperTrained({direct,vehicles,forward:true,finalT:100});
    const short=await createUpperTrained({direct,vehicles,forward:true,finalT:7});
    for (let t=1;t<=7;t++) {
      const wire=fixture(vehicles,direct,t);
      for (const field of direct ? ['truth','slamKnownStarts'] : ['truth','slamAnchorHeadingRad','slamDirectRanges']) {
        Object.defineProperty(wire,field,{get(){throw Error('Accessed unavailable sensor '+field);}});
      }
      const a=full.step(wire), b=short.step(wire);
      assert.equal(a.estimatedPoses.length,vehicles);
      for (const p of a.estimatedPoses) assert.ok(p.length===2 && p.every(Number.isFinite));
      assert.deepEqual(a.estimatedPoses,b.estimatedPoses);
      if (t===1) {
        if (direct) assert.deepEqual(a.estimatedPoses[0],wire.slamAnchorStart);
        else assert.deepEqual(a.estimatedPoses,wire.slamKnownStarts);
      }
    }
  }
});
