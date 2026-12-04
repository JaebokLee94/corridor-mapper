import test from 'node:test';
import assert from 'node:assert/strict';
import {prepareScenario} from '../../drf/prepare-scenario.mjs';
import {withSlamMeasurements} from '../../drf/slam-measurements.mjs';
import {validateMeasuredSnapshot} from '../../drf/pspt.mjs';

test('V1 survey and independent ranging augment the selected receiver only', async () => {
  const input = {scene:'reference', seed:29, vehicles:3, snapshots:2, sigmaP:.75, sigmaD:.4, roughness:0, lambda0:0};
  const base = await prepareScenario({...input, trajectory:'slam-curved'});
  const echo = await prepareScenario({...input, rightMethod:'spline-slam'});
  const ranged = await prepareScenario({...input, rightMethod:'spline-slam-range'});
  assert.deepEqual(echo.truth, ranged.truth);
  assert.deepEqual(echo.wire[0].slamAnchorStart, base.truth[0].p[0]);
  assert.notDeepEqual(echo.wire[0].slamAnchorStart, base.wire[0].configs[0].pHat_i);
  assert.equal(echo.wire[1].slamAnchorStart, undefined);

  for (const [k, snapshot] of ranged.wire.entries()) {
    assert.equal(echo.wire[k].slamDirectRanges, undefined);
    assert.deepEqual(validateMeasuredSnapshot(snapshot), base.wire[k]);
    assert.deepEqual(validateMeasuredSnapshot(snapshot, undefined, 'spline-slam'), echo.wire[k]);
    assert.deepEqual(validateMeasuredSnapshot(snapshot, undefined, 'spline-slam-range'), snapshot);
    assert.equal(snapshot.slamDirectRanges.length, 3);
  }
  const first = ranged.wire[0];
  assert.throws(() => validateMeasuredSnapshot({...first, slamDirectRanges:[...first.slamDirectRanges, first.slamDirectRanges[0]]},
    undefined, 'spline-slam-range'), /repeated/);
  assert.throws(() => validateMeasuredSnapshot({...first, truth:base.truth[0]}, undefined, 'spline-slam-range'), /non-wire/);

  // A 3-4-5 triangle has known distances. Changing sigmaD rescales noise without changing its draw.
  const triangle = {...base, truth: [{p:[[0,0],[3,0],[0,4]]}], wire:[base.wire[0]]};
  const read = sigmaD => withSlamMeasurements({...triangle, input:{...input,sigmaD}}, 'spline-slam-range')
    .wire[0].slamDirectRanges.map(q => q.dHat);
  assert.deepEqual(read(0), [3,4,5]);
  const noisy = read(.4);
  assert.notDeepEqual(noisy, read(0));
  read(.8).forEach((d,k) => assert.ok(Math.abs(d - (2*noisy[k]-[3,4,5][k])) < 1e-12));
  assert.deepEqual(withSlamMeasurements(base,'spline-slam-range').wire[0], first);
});

test('both SLAM modes emit reflected paths from the same maneuvering vehicles and separate cached routes', async () => {
  const {createSceneGeometry, generateScenario, normalizeInput, truePoses} = await import('../../drf/scenario.mjs');
  const {truthCacheKey} = await import('../../drf/truth-cache.mjs');
  const raw={scene:'paper-upper',vehicles:3,snapshots:12,seed:2,sigmaP:0,sigmaD:.4,lambda0:0,roughness:0};
  const ordinary=normalizeInput(raw), curved=normalizeInput({...raw,rightMethod:'spline-slam-range'});
  assert.notEqual(truthCacheKey(ordinary),truthCacheKey(curved));
  const base=createSceneGeometry(ordinary), route=createSceneGeometry(curved);
  assert.deepEqual(base.spans,route.spans);
  const path=Array.from({length:120},(_,k)=>truePoses(k+1,20,route.wallModel,curved.trajectory));
  assert.deepEqual(path[0],truePoses(1,20,base.wallModel));
  for(let i=0;i<20;i++){
    const x=path.map(p=>p[i][0]),y=path.map(p=>p[i][1]);
    assert.ok(x.slice(1).every((v,k)=>v>x[k]));
    assert.ok(Math.max(...y)-Math.min(...y)>1);
    assert.ok(Math.max(...y)<=route.wallGeneration.bounds.ymin-1);
    const cross=(x[20]-x[0])*(y[37]-y[0])-(x[37]-x[0])*(y[20]-y[0]);
    assert.ok(Math.abs(cross)>.01, 'three positions are not collinear');
  }
  const ranged = await generateScenario({...raw,rightMethod:'spline-slam-range'});
  const echo = await prepareScenario({...raw,rightMethod:'spline-slam'});
  assert.deepEqual(ranged.truth,echo.truth);
  for(const [k,wire] of ranged.wire.entries()){
    assert.deepEqual(wire.configs,echo.wire[k].configs);
    assert.deepEqual(ranged.truth[k].p,path[k].slice(0,3));
    assert.equal(wire.slamDirectRanges.length,3);
    for(const pair of ranged.truth[k].configs) for (const spec of pair.specular) {
      const [a,b]=[ranged.truth[k].p[pair.i-1],ranged.truth[k].p[pair.j-1]];
      const distance=p=>Math.hypot(p[0]-spec.s[0],p[1]-spec.s[1]);
      assert.ok(Math.abs(spec.rho-distance(a)-distance(b))<1e-8);
    }
  }
});
