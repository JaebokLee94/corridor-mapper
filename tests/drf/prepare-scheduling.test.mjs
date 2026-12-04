import test from 'node:test';
import assert from 'node:assert/strict';
import { readFile } from 'node:fs/promises';
import { createHash } from 'node:crypto';
import { generateScenario,normalizeInput,createSceneGeometry,generateTruthSnapshot,measureTruthSnapshot } from '../../drf/scenario.mjs';
import { createScenarioPreparer } from '../../drf/prepare-scenario.mjs';
import { truthBankSourceHashes } from '../../tools/build-truth-bank.mjs';

const base = { scene: 'reference', seed: 11, vehicles: 3, snapshots: 3,
  grid: 100, cellStep: .2, roughness: 2, sigmaP: .1, sigmaD: .1 };
const forbiddenCache = { getTruthBundle() { assert.fail('Uncached settings must not access or populate the truth bank'); } };
const withoutTiming = ({ simulatorMs, ...scene }) => scene;

test('uncached worker scheduling preserves geometry, truth and noisy measurements exactly', async () => {
  const prepare = createScenarioPreparer({ cache: forbiddenCache });
  const cases = [
    { seed: 0 },
    { seed: 0xffffffff, scene: 'layered', sigmaP: .2, sigmaD: .3 },
    { seed: 11, scene: 'random', resolution: .2, specular: false },
    { seed: 1, vehicles: 11, sigmaP: 0, sigmaD: .05 },
  ];
  for (const change of cases) {
    const input = Object.freeze({ ...base, ...change }), progress = [], phases = [], cacheEvents = [];
    const expected = await generateScenario(input);
    const actual = await prepare(input, (t, total) => progress.push([t, total]), {
      onPhase: phase => phases.push(phase), onCache: event => cacheEvents.push(event),
    });
    assert.deepEqual(withoutTiming(actual), withoutTiming(expected), JSON.stringify(change));
    assert.deepEqual(progress, [[1, 3], [2, 3], [3, 3]]);
    assert.deepEqual(phases, ['generating']);
    assert.deepEqual(cacheEvents, [{ source: 'uncached', vehicles: input.vehicles, snapshots: input.snapshots }]);
    assert.ok(Number.isFinite(actual.simulatorMs) && actual.simulatorMs >= 0);
  }
});

test('uncached generation makes progress when page timers are unavailable', async t => {
  t.mock.method(globalThis, 'setTimeout', () => { throw new Error('Timer scheduling is unavailable'); });
  const progress = [];
  const scene = await createScenarioPreparer({ cache: forbiddenCache })(base, snapshot => progress.push(snapshot));
  assert.equal(scene.wire.length, base.snapshots);
  assert.deepEqual(progress, [1, 2, 3]);
});

test('uncached generation yields between snapshots so a queued cancellation is observed', async () => {
  let release, cancelled = false, settled = false;
  const progress = [], prepare = createScenarioPreparer({ cache: forbiddenCache,
    yieldTask: () => new Promise(resolve => { release = resolve; }),
  });
  const running = prepare(base, snapshot => {
    progress.push(snapshot);
    if (cancelled) throw new Error('Cancelled');
  });
  const rejection = assert.rejects(running, /Cancelled/).then(() => { settled = true; });
  assert.deepEqual(progress, [1], 'No later snapshot runs before the worker-task yield resumes');
  assert.equal(settled, false);
  cancelled = true;
  release();
  await rejection;
  assert.deepEqual(progress, [1, 2], 'The normal progress callback stops the run before subsequent snapshots');
});

test('current generator matches the verified compatibility fingerprint of the packaged legacy routes', async () => {
  const manifest = JSON.parse(await readFile(new URL('../../assets/truth-cache/manifest.json', import.meta.url), 'utf8'));
  assert.deepEqual(await truthBankSourceHashes(), manifest.compatibleSourceHashes ?? manifest.sourceHashes);
});

// Generated independently at commit 6c921986acb1427ff295ab321ee134b295eb8f7b.
// Each digest covers the complete geometry and the raw and measured packets at
// t=1,9,17. The user-selectable straight route has a separate cache key.
test('non-SLAM physical routes and noisy wire values retain the previous release digests',()=>{
  const fixtures=[
    [{scene:'layered',wallSide:'upper',route:'straight'},'74d0bfc5725bcecc7c0d98002489e6d52b0069d8b72df37036217c7b2f96f1e1'],
    [{scene:'layered',wallSide:'upper'},'19e2f576572522185ece8583871cdf614e226d21b58a1d174f317869c64651f2'],
    [{scene:'layered',wallSide:'lower'},'eea7c1ef5b7abcc6cc7bfe55aca0c6a5041031c3b0a2e10d1000d721a9468722'],
    [{scene:'layered',wallSide:'both'},'3f3cf73ce6a4a184551601575c2376e72eb1d166aab9e04cd11b593069eb0302'],
    [{scene:'paper-upper',wallSide:'upper'},'e3b54467e0bcce081dc7e855a80515f939e2a6a1e8890eac368ad544a41b2ba0'],
    [{scene:'reference'},'0ca9c9599e2fd2cb9eeeaa1099aef6080fb3e785c5c9f5e925bc3e23df74cf59'],
    [{scene:'random'},'0cfa2a370697a32e2ae0f7d882986769d2b2542868df4585041197790b25262e'],
    [{scene:'layered',wallSide:'upper',trajectory:'slam-curved'},'2279801f39d420f4927b072bb25f7d73738600fd78acdd14d3a268729c2a303c'],
  ];
  const digest=value=>createHash('sha256').update(JSON.stringify(value)).digest('hex');
  for(const [route,expected] of fixtures){
    const input=normalizeInput({seed:317,vehicles:3,snapshots:17,roughness:2,cellStep:.2,sigmaP:.3,sigmaD:.4,...route});
    const geometry=createSceneGeometry(input),hashes=[digest(geometry)];
    for(const t of [1,9,17]){
      const raw=generateTruthSnapshot(input,geometry.spans,t,geometry.wallModel);
      hashes.push(digest(raw),digest(measureTruthSnapshot(input,raw)));
    }
    assert.equal(digest(hashes),expected,JSON.stringify(route));
  }
});
