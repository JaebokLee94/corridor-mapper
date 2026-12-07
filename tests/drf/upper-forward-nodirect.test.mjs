import test from 'node:test';
import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import {createRecovery} from '../../drf/upper-trained/forward/nodirect/receiver.mjs';
import {createPSPTEvaluator} from '../../drf/pspt-evaluate.mjs';
import {fixture,truth} from './fixtures/upper-trained-packets.mjs';

const reference = JSON.parse(readFileSync(new URL('./fixtures/upper-forward-nodirect.json', import.meta.url)));
for (const vehicles of [3, 10]) {
  test(`forward upper wall No Direct reproduces the frozen ${vehicles}-vehicle estimator`, () => {
    const receiver = createRecovery({vehicles, finalT: 100, sigmaD: .4});
    const evaluator = createPSPTEvaluator(truth(vehicles));
    for (let t = 1; t <= 100; t++) {
      const wire = fixture(vehicles, false, t);
      for (const key of ['slamDirectRanges', 'slamAnchorHeadingRad', 'truth']) {
        Object.defineProperty(wire, key, {get() { throw Error('Unauthorized input ' + key); }});
      }
      const result = receiver.step(wire);
      const expected = reference[vehicles].find(r => r.t === t);
      if (expected) {
        for (let i = 0; i < vehicles; i++) for (let axis = 0; axis < 2; axis++) {
          assert(Math.abs(result.estimatedPoses[i][axis] - expected.positions[i][axis]) < 1e-6);
        }
        const frame = {t, candidates: [], curves: result.curves};
        const raw = evaluator.step(frame, {diagnostics: {}}).interpolation.rawMap;
        assert(Math.abs(raw.mapF1 - expected.mapF1) < 1e-6);
      }
    }
  });
}
