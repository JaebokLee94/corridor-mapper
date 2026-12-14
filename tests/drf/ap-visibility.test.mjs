import assert from 'node:assert/strict';
import test from 'node:test';
import {apLayouts,apPlans,measureAP} from '../../drf/ap-ranges.mjs';
import {measureSlamWire,receiverWire} from '../../drf/slam-measurements.mjs';
import {makeSpan} from '../../drf/wall.mjs';

// x=10u, y=7+20(u-.5)². At x=5 the first ray to [10,10] is above the
// wall (y=8.33), while the ray from the second site stays below throughout.
const spans=[makeSpan([[0,12],[10,-20],[0,20],[0,0]],1,1,true)];
const poses=[[10,10],[80,5],[80.001,5],[75,0]];
const sample=mode=>measureAP(apLayouts[mode],poses,2,780,.4,apPlans[mode],false,undefined,spans);

test('wall and distance cuts retain exact Uniform 24 noise slots, including either 85 m boundary',()=>{
  const {ranges}=sample('uniform24');
  // AP1 at (-5,5) to (80,5) and AP2 at (0,-40) to (75,0) both span 85 m.
  assert.deepEqual(sample('shadow24'),{ranges:[ranges[1],ranges[3],ranges[4],ranges[7]]});
  assert.throws(()=>measureAP(apLayouts.shadow24,poses,2,780,.4,apPlans.shadow24),/wall spans/);
});

test('each entrance AP keeps its one reading exactly 85 m to the right and drops farther links',()=>{
  const p=[[70,10],[70,-30],[70.001,10],[70.001,-30]];
  const {ranges}=measureAP(apLayouts.single,p,2,780,.4,apPlans.single);
  const limited=measureAP(apLayouts.shadow,p,2,780,.4,apPlans.shadow,false,undefined,[]);
  assert.deepEqual(limited.ranges,[ranges[0],ranges[5]]);
});

test('only visible means cross the receiver boundary, including complete outages and recovery',()=>{
  const direct='spline-slam-range',echo='spline-slam';
  const cfg={seed:780,sigmaD:.4,apMode:'shadow24',leftMethod:echo};
  for(const [t,p,count] of [[1,[[1,2],[3,1]],4],[2,[[10,10],[80,5]],2],[3,[[95,5],[90,4]],0],[4,[[6,1],[8,2]],4]]){
    const wire=measureSlamWire({t,configs:[{i:1,j:2,paths:[]}]},p,cfg,direct,undefined,undefined,spans);
    const d=receiverWire(wire,direct,cfg),e=receiverWire(wire,echo,cfg);
    assert.equal(d.slamAP.ranges.length,count);
    assert.deepEqual(Object.keys(d.slamAP),['ranges']);
    assert(d.slamAP.ranges.every(row=>row.length===4 && row[3]===12));
    assert.deepEqual(e.slamAP,t===1?{ranges:[]}:d.slamAP);
    assert(!('slamDirectRanges' in e || 'slamKnownStarts' in d));
    assert(!('slamAP' in receiverWire(wire,direct,{...cfg,slamVariant:'motion'})));
  }
});

import {makeApSlam} from '../../drf/ap-slam.mjs';
import {simulatorPageSettings} from '../../drf/experiment-settings.mjs';

function measured(p,t,direct,missing){
  const ranges=p.flatMap(([x,y],i)=>apLayouts.shadow.map(([a,b],k)=>[i,-k-1,Math.hypot(x-a,y-b),1]));
  const slamDirectRanges=p.flatMap(([x,y],i)=>p.slice(0,i).map(([a,b],j)=>({i:j+1,j:i+1,dHat:Math.hypot(x-a,y-b)})));
  return {t,configs:[],slamAP:{ranges:t===1&&!direct?[]:ranges.filter(([i,k])=>!missing(i,k))},
    ...(direct?{slamDirectRanges,...(t===1?{slamAnchorStart:p[0]}:{})}:t===1?{slamKnownStarts:p}:{})};
}

for(const n of [3,10])for(const direct of [false,true]){
  const input=simulatorPageSettings({scene:'layered',wallSide:'upper',route:'free',vehicles:n,snapshots:100,
    sigmaD:.4,apMode:'shadow',slamVariant:'geometry',rightMethod:direct?'spline-slam-range':'spline-slam'});
  const p=Array.from({length:n},(_,i)=>[1+i,-2-i*i/4]);
  test('stationary exact solution through partial and total loss and reacquisition: '+n+' cars, direct='+direct,()=>{
    const solver=makeApSlam(input);
    if(direct)assert.throws(()=>solver.step(measured(p,1,true,i=>i===1)),/budget/);
    for(let t=1;t<=10;t++){
      const packet=measured(p,t,direct,(i,k)=>t===2?k===-1:t>=3&&t<=8);
      const fit=solver.step(packet);
      assert.equal(fit.poseEvidence.apRanges,packet.slamAP.ranges.length);
      fit.estimatedPoses.forEach(([x,y],i)=>assert(Math.hypot(x-p[i][0],y-p[i][1])<1e-6));
    }
  });
  test('two clear links preserve the original estimates on turns, stops and reversals: '+n+' cars, direct='+direct,()=>{
    const solver=makeApSlam(input),original=makeApSlam({...input,apMode:'single'});
    const shifts=[[0,0],[1,2],[2,6],[2,6],[1,3],[0,-1],[-1,-5],[0,0]];
    for(const [k,[dx,dy]] of shifts.entries()){
      const packet=measured(p.map(([x,y],i)=>[x+dx,y+dy*(1-i/(2*n))]),k+1,direct,()=>false);
      assert.deepEqual(solver.step(structuredClone(packet)),original.step(packet));
    }
  });
}
