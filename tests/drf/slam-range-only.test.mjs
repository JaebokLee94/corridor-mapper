import test from 'node:test';
import assert from 'node:assert/strict';
import {RangeOnlySlam} from '../../drf/slam-range-only.mjs';
import {receiverWire} from '../../drf/slam-measurements.mjs';

const pairs=[[1,2],[1,3],[2,3]];
const anchor=[8,-2],dist=(a,b)=>Math.hypot(a[0]-b[0],a[1]-b[1]);
function packet(t, d=[3,4,5]) {
  const raw={t,configs:pairs.map(([i,j])=>({i,j,paths:[],get pHat_i(){throw Error('pose leak')}})),
    slamDirectRanges:pairs.map(([i,j],k)=>({i,j,sigmaD:0,dHat:d[k]})),
    get slamKnownStarts(){throw Error('survey leak')}};
  if(t===1)raw.slamAnchorStart=anchor;
  return receiverWire(raw,'spline-slam-range');
}
test('direct-only shape from a 3-4-5 triangle is in an arbitrary gauge about the single surveyed vehicle',()=>{
  const run=new RangeOnlySlam({vehicles:3});
  const first=run.step(packet(1));
  assert.deepEqual(first.estimatedPoses[0],anchor);
  assert.equal(first.knownStartsWorld,undefined);
  assert.equal(first.ambiguous,true);
  for(const [k,[i,j]] of pairs.entries())assert.ok(Math.abs(dist(first.estimatedPoses[i-1],first.estimatedPoses[j-1])-[3,4,5][k])<1e-8);
  const second=run.step(packet(2,[6,8,10]));
  for(const [k,[i,j]] of pairs.entries())assert.ok(Math.abs(dist(second.estimatedPoses[i-1],second.estimatedPoses[j-1])-[6,8,10][k])<.01);
  const invalid=packet(3);invalid.slamDirectRanges.push(invalid.slamDirectRanges[0]);
  assert.throws(()=>run.step(invalid),/repeated/);
  assert.equal(run.step(packet(3)).poseEvidence.directRangeCount,3);
});
test('the upper gauge uses a measured wall normal and sensor order without resolving handedness',()=>{
  const wire=packet(1),points=[anchor,[11,-2],[8,2]];
  for(const c of wire.configs){
    const [x,y]=points[c.i-1];
    c.paths=[{dHat:dist([x,20-y],points[c.j-1])}];
  }
  const solve=w=>new RangeOnlySlam({vehicles:3,sigmaD:0,upperGauge:true}).step(w);
  const first=solve(wire);
  assert.equal(first.ambiguous,true);
  assert.equal(first.poseEvidence.unresolvedOrientation,true);
  // 5° search refined five times leaves < 0.011 m error on a 4 m arm.
  for(const [i,p] of points.entries())assert.ok(dist(first.estimatedPoses[i],p)<.011);
  assert.ok(first.curves.some(line=>line.every(([,y])=>Math.abs(y-10)<.02)));
  wire.configs.reverse();
  assert.deepEqual(solve(wire),first);
  assert.deepEqual(solve(packet(1)),new RangeOnlySlam({vehicles:3,sigmaD:0}).step(packet(1)));
});

test('one anchor supplies no world orientation, no other vehicle coordinate, and no repeated fix',()=>{
  const run=new RangeOnlySlam({vehicles:3});
  assert.throws(()=>run.step({...packet(1),slamAnchorStart:undefined}),/single surveyed/);
  const empty=run.step({...packet(1),slamDirectRanges:[]});
  assert.deepEqual(empty.estimatedPoses,[anchor]);
  assert.throws(()=>run.step({...packet(2),slamAnchorStart:[1,2]}),/single surveyed/);
  assert.equal(run.step(packet(2)).poseEvidence.delayedInitialization,true);
});

test('the learned single-anchor branch selects a gauge from permitted ranges and keeps the measured triangle',()=>{
  let calls=0;
  const run=new RangeOnlySlam({vehicles:3,directPredictor:(n,a)=>({step(configs,ranges){
    calls++;
    assert.equal(n,3);assert.deepEqual(a,anchor);
    for(const c of configs)assert.deepEqual(Object.keys(c).sort(),['i','j','paths']);
    assert.equal(ranges.length,3);
    return [a,[a[0]-3,a[1]],[a[0],a[1]+4]];
  }})});
  const first=run.step(packet(1));
  for(const [i,p] of [anchor,[5,-2],[8,2]].entries())assert.ok(dist(first.estimatedPoses[i],p)<1e-8);
  assert.equal(calls,1);assert.equal(first.poseEvidence.unresolvedOrientation,true);
  run.step(packet(2));assert.equal(calls,2);
});

test('a measured triangle escapes a previous collinear two-edge initialization',()=>{
  const run=new RangeOnlySlam({vehicles:3,sigmaD:0});
  const first=packet(1,[3,5,4]);first.slamDirectRanges.splice(1,1);
  const initial=run.step(first).estimatedPoses;
  assert.equal(dist(initial[0],initial[2]),7);
  const result=run.step(packet(2,[3,5,4]));
  for(const [k,[i,j]] of pairs.entries())assert.ok(Math.abs(dist(result.estimatedPoses[i-1],result.estimatedPoses[j-1])-[3,5,4][k])<.002);
  assert.equal(result.poseEvidence.observedVehicles,3);
  assert.equal(result.poseEvidence.priorOnly,false);
  const noData=run.step({...packet(3),slamDirectRanges:[]});
  assert.equal(noData.poseEvidence.observedVehicles,0);assert.equal(noData.poseEvidence.priorOnly,true);
});

test('late connected ranges only produce V1-relative coordinates after an unregistered first snapshot',()=>{
  const run=new RangeOnlySlam({vehicles:3});
  const first=packet(1);first.slamDirectRanges=first.slamDirectRanges.slice(0,1);
  assert.deepEqual(run.step(first).estimatedPoses,[anchor]);
  for(let t=2;t<=3;t++){
    const next=run.step(packet(t)),shape=next.relativePoses;
    assert.deepEqual(next.estimatedPoses,[]);assert.deepEqual(next.anchorWorld,anchor);
    assert.deepEqual(next.curves,[]);assert.equal(next.poseEvidence.worldFrameRegistered,false);
    assert.deepEqual(shape[0],[0,0]);
    for(const [k,[i,j]] of pairs.entries())assert.ok(Math.abs(dist(shape[i-1],shape[j-1])-[3,4,5][k])<1e-8);
  }
});
