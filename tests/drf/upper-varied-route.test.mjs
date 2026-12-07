import test from 'node:test';
import assert from 'node:assert/strict';
import { createHash } from 'node:crypto';
import { gzipSync } from 'node:zlib';
import { normalizeInput,createSceneGeometry,generateTruthSnapshot,measureTruthSnapshot,truePoses } from '../../drf/scenario.mjs';
import { createUpperVariedRoute,UPPER_VARIED_ROUTE } from '../../drf/upper-varied-route.mjs';
import { evaluateWall } from '../../drf/wall.mjs';
import { truthCacheKey } from '../../drf/truth-cache.mjs';
import { liveDgxInitialHeading } from '../../drf/live-dgx-heading.mjs';
import { preparePublicScenario } from '../../drf/public-measure.mjs';

const input = {scene:'paper-upper',wallSide:'upper',vehicles:10,snapshots:100,trajectory:UPPER_VARIED_ROUTE,
  seed:1515710366,rightMethod:'spline-slam-range',slamInitialHeading:true};
test('varied routes reproduce the training plant and its instantaneous initial course', () => {
  // Independent, frozen training-plant output, seed 4136300000, ten cars, 100 frames.
  const wall = createSceneGeometry(normalizeInput({...input,trajectory:'slam-curved',seed:979503116})).wallModel;
  const route = createUpperVariedRoute(1117309268,wall);
  const trajectory = Array.from({length:100},(_,t) => route.posesAt(t,10));
  const digest = createHash('sha256').update(JSON.stringify(trajectory)).digest('hex');
  assert.equal(digest,'1a798c2bad9f79eb2cb1a3ba498750b7da6fb265ab9a6b346afd6e55bdbb15da');
  assert.equal(route.headingRad,0.01651669320980153);
  const [start] = route.posesAt(0,1), [next] = route.posesAt(1e-5,1);
  assert.ok(Math.abs(Math.atan2(next[1]-start[1],next[0]-start[0])-route.headingRad)<1e-6);
});

test('fleet and duration prefixes share a wall, measurements, bearing and protected physical cache identity', () => {
  const fleet = normalizeInput(input), small = normalizeInput({...input,vehicles:3,snapshots:7});
  const geometry = createSceneGeometry(fleet), other = createSceneGeometry(small);
  const legacy = normalizeInput({...input,trajectory:'slam-curved'}), old = createSceneGeometry(legacy);
  assert.deepEqual(geometry.walls,old.walls);
  assert.notDeepEqual(truePoses(1,3,geometry.wallModel,fleet.trajectory),truePoses(1,3,old.wallModel,legacy.trajectory));
  assert.equal(truthCacheKey(fleet),truthCacheKey(small));
  assert.notEqual(truthCacheKey(fleet),truthCacheKey(legacy));
  assert.notEqual(truthCacheKey(fleet),truthCacheKey(normalizeInput({...input,requireInitialV1Heading:true})));
  const {cameraBounds:[xmin,xmax,ymin,ymax]}=geometry;
  for (let t=1;t<=100;t+=.5) {
    const positions=truePoses(t,10,geometry.wallModel,fleet.trajectory);
    if (t<=7) assert.deepEqual(positions.slice(0,3),truePoses(t,3,other.wallModel,small.trajectory));
    for(const [i,[x,y]] of positions.entries()) {
      assert.ok(x>=xmin && x<=xmax && y>=ymin && y<=ymax);
      assert.ok(evaluateWall(geometry.wallModel,x,1).value-y>=2-1e-12);
      for(const [ox,oy] of positions.slice(0,i)) assert.ok(Math.hypot(x-ox,y-oy)>=.65);
    }
  }
  for (const t of [1,7]) {
    const frame = generateTruthSnapshot({...fleet,requireInitialV1Heading:true},geometry.spans,t,geometry.wallModel);
    const three = generateTruthSnapshot({...small,requireInitialV1Heading:true},other.spans,t,other.wallModel);
    assert.deepEqual(frame.p.slice(0,3),three.p);
    assert.deepEqual(frame.configs.filter(c=>c.j<=3),three.configs);
    const measured = measureTruthSnapshot({...input,vehicles:3},frame).wire;
    assert.deepEqual(measured,measureTruthSnapshot({...input,vehicles:3},three).wire);
    assert.equal(Object.hasOwn(measured,'slamAnchorHeadingRad'),t===1);
    if (t===1) {
      assert.equal(liveDgxInitialHeading(small,other,three.p[0]),measured.slamAnchorHeadingRad);
      assert.throws(()=>liveDgxInitialHeading(small,other,[0,0]),/V1 initial position/);
    }
  }
});

test('an older public DGX rejecting the new route falls back to the requested browser plant', async t => {
  const raw = {...input,vehicles:3,snapshots:2,roughness:1,lambda0:1,cellStep:.1};
  const descriptor = Object.getOwnPropertyDescriptor(globalThis,'location');
  Object.defineProperty(globalThis,'location',{value:{origin:'https://jaeboklee94.github.io'},configurable:true});
  t.after(()=>descriptor ? Object.defineProperty(globalThis,'location',descriptor) : delete globalThis.location);
  const stale = {spans:[{}],domain:[0,100,-20,50],wallGeneration:{trajectory:'slam-curved'}};
  t.mock.method(globalThis,'fetch',async () => new Response(gzipSync(JSON.stringify({start:1,end:2,
    geometry:stale,frames:[{t:1},{t:2}]}))));
  const result = await preparePublicScenario(raw);
  assert.equal(result.measurementBackend,'browser-fallback');
  assert.equal(result.wallGeneration.trajectory,UPPER_VARIED_ROUTE);
  assert.equal(result.wire[0].slamAnchorHeadingRad,liveDgxInitialHeading(normalizeInput(raw),result,result.truth[0].p[0]));
});

test('unsupported explicit requests are rejected and older SLAM packets retain their native path', () => {
  for(const change of [{vehicles:4},{snapshots:101},{scene:'layered'},{wallSide:'both'}])
    assert.throws(()=>normalizeInput({...input,...change}),/varied upper-wall route/);
  assert.equal(normalizeInput({...input,trajectory:undefined}).trajectory,'slam-curved');
});
