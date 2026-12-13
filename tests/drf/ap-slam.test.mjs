import assert from 'node:assert/strict';
import test from 'node:test';
import {makeApSlam} from '../../drf/ap-slam.mjs';

const input={rightMethod:'spline-slam',slamVariant:'geometry',vehicles:3,sigmaD:.4,wallSide:'upper',snapshots:5};
const initial={t:1,configs:[],slamKnownStarts:[[0,0],[10,0],[3,3]]};
const frame=(t,stopped,ranges)=>({t,configs:[],slamAP:{stopped,ranges}});

test('single surveyed AP reduces to a scalar Gaussian update along its radius',()=>{
  const solver=makeApSlam(input);
  solver.step(initial);
  const {estimatedPoses:[[x,y]],poseEvidence}=solver.step(frame(2,[],[[0,-1,42]]));
  assert.equal(x,0);
  assert(Math.abs(y-2*1.5**2/(1.5**2+.4**2))<1e-9);
  assert.equal(poseEvidence.apRanges,1);
  assert.equal(poseEvidence.priorOnly,false);
});

test('two mobile APs resolve either local circle branch and carry the previous estimate across a handoff',()=>{
  for(const sign of [-1,1]){
    const solver=makeApSlam({...input,sigmaD:0});
    solver.step({...initial,slamKnownStarts:[[0,0],[10,0],[3,3*sign]]});
    // Two circles intersect at (3, +/-4). Only continuity gives a local sign.
    const {estimatedPoses:p,poseEvidence}=solver.step(frame(2,[0,1],[[0,1,10],[2,0,5],[2,1,Math.sqrt(65)]]));
    assert.equal(poseEvidence.apRanges,2);
    assert.deepEqual(p.slice(0,2),initial.slamKnownStarts.slice(0,2));
    assert(Math.hypot(p[2][0]-3,p[2][1]-4*sign)<.005);
    const {estimatedPoses:q}=solver.step(frame(3,[2,1],[[0,1,9],[0,2,Math.sqrt(20)]]));
    assert.deepEqual(q[2],p[2]);
    assert(q[0][0]>.9);
  }
});

test('temporary APs keep reflecting while stationary',()=>{
  const solver=makeApSlam(input);
  const configs=[[1,2],[1,3],[2,3]].map(([i,j])=>{
    const [x,y]=initial.slamKnownStarts[i-1],[a,b]=initial.slamKnownStarts[j-1];
    return {i,j,paths:[{dHat:Math.hypot(x-a,40-y-b)}]};
  });
  solver.step({...initial,configs});
  const r=solver.step({...frame(2,[0,1],[[2,0,Math.hypot(3,3)],[2,1,Math.hypot(7,3)]]),configs});
  assert.equal(r.poseEvidence.observedVehicles,3);
  assert.deepEqual(r.estimatedPoses.slice(0,2),initial.slamKnownStarts.slice(0,2));
});

test('AP observations require unique stopped senders and one survey only',()=>{
  const solver=makeApSlam(input);
  assert.throws(()=>makeApSlam({...input,rightMethod:'spline-slam-range'}),/No Direct/);
  assert.throws(()=>solver.step(frame(2,[1],[[0,1,8]])),/consecutive/);
  assert.throws(()=>solver.step({...initial,...frame(1,[1],[])}),/Invalid AP/);
  solver.step(initial);
  for(const ap of [frame(2,[1],[[1,1,0]]),frame(2,[1,1],[]),frame(2,[],[[0,2,4]]),
    frame(2,[1,2],[[1,2,7],[2,1,7]]),frame(2,[],[[0,-3,7]]),frame(2,[],[[0,-1,NaN]])])
    assert.throws(()=>solver.step(ap),RangeError);
  assert.throws(()=>solver.step({...initial,...frame(2,[1],[])}),/surveyed starts/);
});
