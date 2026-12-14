import test from 'node:test';
import assert from 'node:assert/strict';
import {Worker} from 'node:worker_threads';
import {EchoComparison,estimateFinalMaps} from '../../drf/echo-comparison.mjs';
import {prepareScenario} from '../../drf/prepare-scenario.mjs';
import {simulatorPageSettings} from '../../drf/experiment-settings.mjs';
import {workerMethod} from '../../drf/method-client.mjs';
import {createRunEngine} from '../../drf/run-engine.mjs';
import {driveSlamRevision} from '../../drf/right-methods.mjs';

const drive='drive-slam',survey='drive-slam-survey';
const base={vehicles:3,wallSide:'upper',sigmaD:.4,lambda0:0,roughness:0};

test('Geometry + two APs and Drive retain the interior bend on the shared free drive',async t=>{
  const input=simulatorPageSettings({...base,scene:'layered',seed:1931691064,route:'free',speedProfile:'variable',
    snapshots:100,sigmaP:0,resolution:.6,grid:150,cellStep:.02,specular:true,sigmaDGeometry:2.46,
    sigmaM:2,deltaM:12,deltaD:15,splineInitializer:'spatial-tangent-20261204',slamModel:'drive-sensors-20261214',
    leftMethod:'spline-slam-range',leftSlamVariant:'geometry',apMode:'single',rightMethod:drive});
  const {domain,wire}=await prepareScenario(input);
  const model=new EchoComparison(input,domain);
  t.after(()=>model.close());
  await model.loadModel();
  let live;
  for(const packet of wire){
    live=await model.step(packet);
    if(packet.t<35)continue;
    for(const wall of Object.values(live)){
      assert.ok(wall.curves.some(line=>line[0][0]<29 && line.at(-1)[0]>36),`gap at t=${packet.t}`);
    }
  }
  const final=await estimateFinalMaps(input,domain,wire);
  for(const side of ['echoSpline','guarded']){
    const wall=live[side];
    assert.ok(wall.interpolatedCurves.some(line=>line[0][0]<32.5 && line.at(-1)[0]>32.5));
    assert.ok(wall.supportedCurves.every(line=>line.at(-1)[0]<32.5 || line[0][0]>32.5));
    for(const key of ['curves','supportedCurves','interpolatedCurves','estimatedPoses'])
      assert.deepEqual(final[side][key],wall[key]);
  }
});

test('both drive workers receive only declared sensors and match reversed local lanes on every prefix',async t=>{
  const input=simulatorPageSettings({...base,seed:731865,route:'free',speedProfile:'variable',snapshots:20,
    grid:100,leftMethod:drive,rightMethod:survey});
  const messages=[],frames=[];
  let scenario,status;
  const engine=createRunEngine({
    emit:event=>{
      if(event.type==='prepared')scenario=event.scenario;
      if(event.type==='frame')frames.push(event.frame.methods);
      status=event;
    },
    createMethod:(side,cfg,domain)=>{
      const worker=new Worker(new URL('../../tools/simulation-worker.mjs',import.meta.url),{workerData:{mode:'estimator'}});
      messages.push(t.mock.method(worker,'postMessage').mock);
      return workerMethod(worker,side,cfg,domain);
    }
  });
  await engine.command({type:'start',requestId:1,input});
  assert.equal(status.mode,'done',status.message);
  assert.equal(frames.length,20);
  assert.deepEqual(messages.map(m=>m.calls[0].arguments[0].rightMethod),[drive,survey]);
  for(const {calls} of messages){
    const [init,...steps]=calls.map(call=>call.arguments[0]);
    assert.deepEqual(init,{type:'init',side:'guarded',vehicles:3,rightMethod:init.rightMethod,snapshots:20,sigmaR:.4,
      slamModel:driveSlamRevision,slamVariant:init.rightMethod===survey?'drive-survey':'drive',wallSide:'upper'});
    assert.equal(steps.length,20);
    for(const {snapshot:w} of steps){
      const keys=['t','configs','slamDirectRanges',w.t===1?'slamAnchorStart':'slamDrive'];
      if(w.t===1 && init.rightMethod===survey)keys.push('slamDriveStarts');
      assert.deepEqual(Object.keys(w).sort(),keys.sort());
      assert.ok(w.configs.every(c=>Object.keys(c).sort().join()==='i,j,paths'));
    }
  }
  // A shorter horizon and different route metadata must not affect this shared prefix.
  const local=new EchoComparison(simulatorPageSettings({...base,route:'straight',seed:19,snapshots:15,
    leftMethod:survey,rightMethod:drive}));
  t.after(()=>local.close());
  await local.loadModel();
  const live=[],published=[];
  for(const [k,wire] of scenario.wire.slice(0,15).entries()){
    const result=await local.step(wire);
    for(const [slot,other] of [['guarded','echoSpline'],['echoSpline','guarded']]){
      const {estimatedPoses,curves}=result[slot];
      assert.deepEqual(estimatedPoses,frames[k][other].estimatedPoses);
      assert.deepEqual(curves,frames[k][other].curves);
      live.push({estimatedPoses,curves});
      published.push(structuredClone(live.at(-1)));
    }
  }
  assert.ok(live.some(row=>row.curves.length));
  assert.deepEqual(live,published);
});

// A rigid 3-4-5 triangle. Exact measurements keep the direct innovations
// zero. These controls and expected world displacements are hand specified.
for(const rightMethod of [drive,survey])test(rightMethod+' integrates turns before travel and rejects a second bearing',t=>{
  const model=new EchoComparison(simulatorPageSettings({...base,rightMethod,snapshots:12}),undefined,'guarded');
  t.after(()=>model.close());
  const starts=[[11,5],[14,5],[11,9]],pairs=[[1,2,3],[1,3,4],[2,3,5]];
  const packet={configs:pairs.map(([i,j])=>({i,j,paths:[]})),
    slamDirectRanges:pairs.map(([i,j,dHat])=>({i,j,dHat,sigmaD:.4}))};
  const step=(t,speed,yawRate,headingRad)=>model.stepRight({...packet,t,...(t===1?
    {slamAnchorStart:starts[0],slamDriveStarts:starts}:{slamDrive:starts.map(()=>({speed,yawRate,headingRad}))})});
  if(rightMethod===drive)assert.throws(()=>model.stepRight({...packet,t:1,slamAnchorStart:starts[0],
    slamDirectRanges:packet.slamDirectRanges.slice(1)}),/complete initial range/);
  const first=step(1);
  assert.equal(first.ambiguous,rightMethod===drive);
  const expected=[[0,0],[1,0],[1,1],[1,1],[1,0],[3,0],[4,0]];
  const observations=[first,step(2,2,0,0),step(3,2,Math.PI),step(4,0,0),step(5,-2,0),step(6,4,-Math.PI)];
  // A rejected last reading must not rotate V1 before the corrected retry.
  const invalid=starts.map(()=>({speed:2,yawRate:Math.PI}));
  invalid[2].headingRad=0;
  assert.throws(()=>model.stepRight({...packet,t:7,slamDrive:invalid}),/heading|bearing/i);
  observations.push(step(7,2,0));
  if(rightMethod===drive)for(let k=8;k<=12;k++)assert.ok(step(k,2,0).ambiguous);
  // With V1 alone all rigid orientations and reflections fit equally well.
  // Check only V1 then. 1e-9 m covers Float64 roundoff in the exact updates.
  for(const [k,[dx,dy]] of expected.entries())for(let i=0;i<(rightMethod===drive?1:3);i++){
    const [x,y]=observations[k].estimatedPoses[i];
    assert.ok(Math.hypot(x-starts[i][0]-dx,y-starts[i][1]-dy)<1e-9);
  }
});
