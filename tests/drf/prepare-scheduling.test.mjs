import test from 'node:test';
import assert from 'node:assert/strict';
import { readFile } from 'node:fs/promises';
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

// Frozen from the independent 6c92198 release. Coordinates and path lengths
// are in metres. The 1e-8 m absolute tolerance covers libm/float64 differences
// and 10-decimal fixture storage, far below the simulator's measurement noise.
test('physical routes and measured echoes agree with previous-release samples',async()=>{
  const fixture=JSON.parse(await readFile(new URL('./fixtures/physical-routes-6c92198.json',import.meta.url),'utf8'));
  function close(values,expected,label){
    assert.equal(values.length,expected.length,label);
    values.forEach((v,i)=>assert.ok(Math.abs(v-expected[i])<=1e-8,
      label+'['+i+']: '+v+' vs '+expected[i]));
  }
  for(const route of fixture.routes){
    const input=normalizeInput({...fixture.settings,...route.input}),g=createSceneGeometry(input);
    const name=JSON.stringify(route.input);
    for(const [side,wall] of route.walls.entries()){
      const spans=g.spans.filter(s=>s.wall===side);
      assert.equal(spans.length,wall.count,name+' wall '+side);
      if(!spans.length)continue;
      for(const [i,f] of [0,.25,.5,.75,1].entries()){
        const {C}=spans[Math.round(f*(spans.length-1))];
        const midpoint=[0,1].map(axis=>C[0][axis]+.5*(C[1][axis]+.5*(C[2][axis]+.5*C[3][axis])));
        close(midpoint,wall.samples[i],name+' wall '+side+' sample '+i);
      }
    }
    for(const frame of route.frames){
      const raw=generateTruthSnapshot(input,g.spans,frame.t,g.wallModel);
      const {wire}=measureTruthSnapshot(input,raw),label=name+' t='+frame.t;
      assert.deepEqual([raw.t,wire.t],[frame.t,frame.t],label);
      assert.equal(raw.p.length,frame.poses.length,label);
      raw.p.forEach((pose,i)=>close(pose,frame.poses[i],label+' V'+(i+1)));
      assert.equal(raw.configs.length,frame.pairs.length,label);
      assert.equal(wire.configs.length,frame.pairs.length,label);
      for(const [k,expected] of frame.pairs.entries()){
        const c=raw.configs[k],w=wire.configs[k],pairLabel=label+' pair '+expected.ids.join('-');
        assert.deepEqual([c.i,c.j],expected.ids,pairLabel);
        assert.deepEqual([w.i,w.j],expected.ids,pairLabel);
        close(w.pHat_i,frame.pHat[w.i-1],pairLabel+' measured Tx');
        close(w.pHat_j,frame.pHat[w.j-1],pairLabel+' measured Rx');
        for(const kind of ['specular','diffuse']){
          assert.equal(c[kind].length,expected[kind].length,pairLabel+' '+kind);
          c[kind].forEach((q,j)=>{
            const [wall,x,y,rho]=expected[kind][j];
            assert.equal(q.wall,wall,pairLabel+' '+kind+' wall');
            close([...q.s,q.rho],[x,y,rho],pairLabel+' '+kind+' '+j);
          });
        }
        close(w.paths.map(p=>p.dHat),expected.dHat,pairLabel+' measured ranges');
      }
    }
  }
});
