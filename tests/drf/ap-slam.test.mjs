import assert from 'node:assert/strict';
import test from 'node:test';
import {makeApSlam} from '../../drf/ap-slam.mjs';
import {apLayouts,measureAP} from '../../drf/ap-ranges.mjs';
import {receiverWire} from '../../drf/slam-measurements.mjs';

const input={rightMethod:'spline-slam',slamVariant:'geometry',vehicles:3,sigmaD:.4,wallSide:'upper',snapshots:5,apMode:'fixed1'};
const starts=[[0,0],[10,0],[3,3]];
const frame=(t,ranges=[])=>({t,configs:[],slamAP:{ranges},...(t===1?{slamKnownStarts:starts}:{})});

test('single surveyed AP reduces to a scalar Gaussian update along its radius',()=>{
  const solver=makeApSlam(input);
  solver.step(frame(1));
  const {estimatedPoses:[[x,y]],poseEvidence}=solver.step(frame(2,[[0,-1,42]]));
  assert.equal(x,0);
  assert(Math.abs(y-2*1.5**2/(1.5**2+.4**2))<1e-9);
  assert.equal(poseEvidence.apRanges,1);
});

test('fixed AP ranges use surveyed sites and common noise, only on the matching receiver',()=>{
  const truth=[[3,-36],[60,0],[0,0]];
  const exact=measureAP(apLayouts.fixed2,truth,2,123,0);
  assert.deepEqual(exact.ranges.slice(0,3),[[0,-1,5],[1,-1,Math.sqrt(5200)],[2,-1,40]]);
  assert.deepEqual(exact.ranges.at(-1),[2,-2,Math.hypot(100,40)]);
  const pair=measureAP(apLayouts.fixed2,truth,2,123,.4);
  assert.deepEqual(pair.ranges.slice(0,3),measureAP(apLayouts.fixed1,truth,2,123,.4).ranges);
  const wire=frame(2,pair.ranges);
  assert(!('slamAP' in receiverWire(wire,'spline-slam')));
  assert(!('slamAP' in receiverWire(wire,'spline-slam-range',input)));
  assert.throws(()=>receiverWire(wire,'spline-slam',input),/incompatible/);
  assert.deepEqual(receiverWire(wire,'spline-slam',{apMode:'fixed2'}),wire);
});

test('each fixed layout preserves a stationary survey under exact independent ranges',()=>{
  for(const [apMode,sites] of Object.entries(apLayouts)){
    const solver=makeApSlam({...input,apMode});
    for(const [x,y] of sites)assert(x<=0||x>=100||y<=-35);
    for(const [k,[x,y]] of sites.entries())
      for(const [a,b] of sites.slice(0,k))assert(Math.hypot(a-x,b-y)>=5);
    solver.step(frame(1));
    const ranges=starts.flatMap(([x,y],i)=>sites.map(([a,b],k)=>[i,-1-k,Math.sqrt((a-x)**2+(b-y)**2)]));
    const result=solver.step(frame(2,ranges));
    assert.equal(result.poseEvidence.apRanges,sites.length*3);
    assert(result.estimatedPoses.every(([x,y],i)=>Math.hypot(x-starts[i][0],y-starts[i][1])<1e-9));
  }
});

test('no vehicle may provide an AP range, duplicate an edge or supply a second survey',()=>{
  const solver=makeApSlam(input);
  assert.throws(()=>makeApSlam({...input,rightMethod:'spline-slam-range'}),/No Direct/);
  assert.throws(()=>makeApSlam({...input,apMode:'mobile'}),/layout/);
  assert.throws(()=>solver.step(frame(2)),/consecutive/);
  assert.throws(()=>solver.step(frame(1,[[0,-1,8]])),/Invalid AP/);
  solver.step(frame(1));
  for(const ranges of [[[1,0,3]],[[1,-1,8],[1,-1,8]],[[0,-2,7]],[[0,-1,NaN]],[[3,-1,5]]])
    assert.throws(()=>solver.step(frame(2,ranges)),RangeError);
  assert.throws(()=>solver.step({...frame(2),slamKnownStarts:starts}),/surveyed starts/);
});
