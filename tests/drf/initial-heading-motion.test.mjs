import assert from 'node:assert/strict';
import test from 'node:test';
import {createRangeRateEstimator} from '../../drf/range-recovery/initial-heading-motion.mjs';
import {JointRangeRecovery} from '../../drf/joint-range-recovery.mjs';
import {generateScenario,truePoses} from '../../drf/scenario.mjs';
import {receiverWire} from '../../drf/slam-measurements.mjs';

const anchor=[4,2], heading=.62, pairs=[[1,2],[1,3],[2,3]];
const poses=k=>[[4+.22*k,2+.16*k],[8+.30*k,4-.1*k],[15-.17*k,8+.1*k]];
const ranges=k=>[15+.08*k,18+.20*k,14+.10*k];
function near(actual,expected,tolerance=1e-12){
  assert.equal(actual.length,expected.length);
  for(let i=0;i<expected.length;i++)assert.ok(Math.abs(actual[i]-expected[i])<=tolerance,`${actual[i]} vs ${expected[i]}`);
}

test('reporting motion matches frozen H200 float64 outputs and freezes the shift after 16 intervals',()=>{
  // Independent frozen CUDA replay on this explicit synthetic sequence, sigmaD=.4m.
  const refs=new Map([[0,[0,0]],[1,[.12465715761194829,.08755861528812821]],
    [8,[.5810593450870652,.4032871575023117]],[16,[1.2269113513319225,.8527588572293658]]]);
  const state=createRangeRateEstimator(anchor,heading);
  const a=-.83,c=Math.cos(a),s=Math.sin(a);
  const transform=([x,y])=>[3+c*x-s*y,-4+s*x+c*y];
  const rotated=createRangeRateEstimator(transform(anchor),heading+a);
  for(let k=0;k<25;k++){
    const p=poses(k),report=state.step(p,ranges(k));
    const other=rotated.step(p.map(transform),ranges(k));
    if(refs.has(k)||k>16)near(report.shift,refs.get(Math.min(k,16)));
    for(let j=0;j<p.length;j++)near(other.positions[j],transform(report.positions[j]));
    for(const [i,j] of pairs)near(report.positions[i-1].map((x,d)=>x-report.positions[j-1][d]),p[i-1].map((x,d)=>x-p[j-1][d]));
  }
});

test('an unavailable or nonpositive range cannot contaminate another pair or the reported position',()=>{
  const a=createRangeRateEstimator(anchor,heading),b=createRangeRateEstimator(anchor,heading);
  const initial=ranges(0);
  near(a.step(poses(0),[Infinity,initial[1],initial[2]]).shift,
    b.step(poses(0),[NaN,initial[1],initial[2]]).shift);
  const reference=b.step(poses(1),ranges(1));
  near(a.step(poses(1),ranges(1)).shift,reference.shift);
  assert.ok(Math.hypot(...reference.shift)>0);
  near(a.step(poses(2),[0,-1,NaN]).shift,reference.shift);
  const perfect=createRangeRateEstimator(anchor,heading,0);
  for(let k=0;k<5;k++){
    const p=poses(k), exact=pairs.map(([i,j])=>Math.hypot(...p[i-1].map((v,d)=>v-p[j-1][d])));
    near(perfect.step(p,exact).shift,[0,0]);
  }
});

test('the simulator emits only the instantaneous V1 direction; sensor projection strips it from other modes and later frames',async()=>{
  const input={scene:'reference',seed:29,vehicles:3,snapshots:2,sigmaP:.75,sigmaD:.4,roughness:0,lambda0:0,rightMethod:'spline-slam-range'};
  const on=await generateScenario({...input,slamInitialHeading:true}),off=await generateScenario(input);
  const [first,next]=on.wire;
  const h=1e-5, pos=t=>truePoses(t,3,on.wallModel,on.input.trajectory)[0];
  const [a,b]=[pos(1-h),pos(1+h)];
  near([first.slamAnchorHeadingRad],[Math.atan2(b[1]-a[1],b[0]-a[0])],1e-7);
  assert.deepEqual(on.truth,off.truth);
  const {slamAnchorHeadingRad,...plain}=first;
  assert.deepEqual(plain,off.wire[0]);assert.deepEqual(next,off.wire[1]);
  assert.ok(!Object.hasOwn(next,'slamAnchorHeadingRad'));
  const trap=packet=>Object.defineProperty({...packet},'slamAnchorHeadingRad',{get(){throw Error('unavailable heading read');}});
  assert.deepEqual(receiverWire(trap(first),'spline-slam-range'),receiverWire(plain,'spline-slam-range'));
  assert.ok(!Object.hasOwn(receiverWire(trap(first),'spline-slam',{slamInitialHeading:true}),'slamAnchorHeadingRad'));
  assert.ok(!Object.hasOwn(receiverWire(trap(next),'spline-slam-range',{slamInitialHeading:true}),'slamAnchorHeadingRad'));
});

test('Direct projects canonical pair ranges, excludes forbidden sensors, corrects only the fleet report, and preserves the recorded maps',()=>{
  function packet(t,flipped=false){
    const p=poses(t-1);
    const configs=pairs.map(([i,j])=>({i,j,paths:[{dHat:Math.hypot(p[i-1][0]-p[j-1][0],32-p[i-1][1]-p[j-1][1]),sigmaD:.4}],
      get pHat_i(){throw Error('world pose leak');}}));
    const direct=pairs.map(([i,j],k)=>({i,j,dHat:ranges(t-1)[k],sigmaD:.4}));
    if(t===4)direct.splice(1,1);
    if(t===5)direct[0].dHat=-.1;
    if(t===6)direct.length=0;
    if(flipped){direct.reverse();for(const d of direct)[d.i,d.j]=[d.j,d.i];}
    const wire={t,configs,slamDirectRanges:direct,get moves(){throw Error('motion leak');}};
    if(t===1)Object.assign(wire,{slamAnchorStart:anchor,slamAnchorHeadingRad:heading});
    else Object.defineProperty(wire,'slamAnchorHeadingRad',{get(){throw Error('future heading leak');}});
    return wire;
  }
  function engine(enabled){
    return new JointRangeRecovery({vehicles:3,direct:true,slamInitialHeading:enabled,mapStride:4,finalT:21,poseSteps:0,
      poseEstimator:{step(w){
        assert.equal('moves' in w,false);
        assert.equal('pHat_i' in w.configs[0],false);
        assert.equal('slamAnchorHeadingRad' in w,Boolean(enabled && w.t===1));
        return poses(w.t-1);
      }},
      profileFactory:()=>({observe(){},curves(lines){return [...lines,[[0,16],[20,16]]];}})});
  }
  const partial=packet(1);partial.slamDirectRanges.length=1;
  const waiting=engine(true).step(partial);
  assert.equal(waiting.poseEvidence.initialHeadingUsed,false);
  assert.deepEqual(waiting.estimatedPoses,[anchor]);
  const on=engine(true),off=engine(false),reordered=engine(true),oracle=createRangeRateEstimator(anchor,heading);
  const invalidHeading=packet(1);invalidHeading.slamAnchorHeadingRad=Infinity;
  assert.throws(()=>on.step(invalidHeading),/heading/);
  const bad=packet(1);bad.slamDirectRanges[1].dHat=NaN;
  assert.throws(()=>on.step(bad),/range/);
  const snapshots=[];let sawCorrection=false,sawWalls=false;
  for(let t=1;t<=21;t++){
    const p=packet(t),a=on.step(p),b=off.step(packet(t)),d=reordered.step(packet(t,true));
    const lengths=pairs.map(([i,j])=>p.slamDirectRanges.find(r=>r.i===i&&r.j===j)?.dHat??NaN);
    const wanted=oracle.step(b.estimatedPoses,lengths);
    assert.deepEqual(d.estimatedPoses,a.estimatedPoses);assert.deepEqual(a.estimatedPoses,wanted.positions);
    assert.deepEqual(a.curves,b.curves);assert.deepEqual(a.mapUpdated,b.mapUpdated);
    assert.equal(a.poseEvidence.initialHeadingUsed,true);assert.ok(!b.poseEvidence.initialHeadingUsed);
    sawCorrection ||= Math.hypot(...wanted.shift)>.01; sawWalls ||= a.curves.length>0;
    snapshots.push([a,JSON.stringify(a)]);
  }
  assert.ok(sawCorrection && sawWalls);
  for(const [snapshot,original] of snapshots)assert.equal(JSON.stringify(snapshot),original);
});
