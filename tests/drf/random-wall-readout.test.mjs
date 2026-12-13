import test from 'node:test';
import {createPoseMap, createRandomField} from '../../drf/upper-trained/general/random-field/receiver.mjs';
import {createField} from '../../drf/upper-trained/general/random-field/runtime.mjs';
import {createCrossWall} from '../../drf/upper-trained/general/cross-wall.mjs';
import assert from 'node:assert/strict';
import {EchoComparison} from '../../drf/echo-comparison.mjs';
import {experimentSettings, simulatorSettings} from '../../drf/experiment-settings.mjs';
import {workerMethod} from '../../drf/method-client.mjs';
import {randomPoseReadoutRevision, randomWallReadoutRevision, randomFormationRevision} from '../../drf/near-echo-revision.mjs';

const scene = {scene:'layered', wallSide:'upper', route:'random', snapshots:100, sigmaP:0, sigmaD:.4,
  roughness:0, lambda0:0, resolution:.6, specular:true};
const selected = {"echo3": "plus"};
const cases = [
  // Method, fleet size, original field readout, current readout
  ['spline-slam',3,'field-adaptive','field-drift'],
  ['spline-slam-range',3,'field-bounded','field-omit'],
  ['spline-slam',10,'field-adaptive','field-omit'],
  ['spline-slam-range',10,'field-full','field-omit']
];

test('new random-wall runs and worker replays select the versioned wall model independently of pose', async () => {
  for(const [rightMethod,vehicles,previous,legacyArm] of cases) {
    const model=selected[(rightMethod==='spline-slam'?'echo':'direct')+vehicles];
    const jointCov=rightMethod==='spline-slam'&&vehicles===10;
    const expectedArm=jointCov?'field-jointcov':model?'field-signals':legacyArm;
    const input=simulatorSettings({...scene,rightMethod,vehicles});
    const {randomWallReadoutRevision:version,...archived}=input;
    const formation=vehicles===10 && rightMethod==='spline-slam-range';
    const directional=vehicles===3 ? rightMethod==='spline-slam-range' : rightMethod==='spline-slam';
    const drift=!directional;
    const omit=legacyArm==='field-omit';
    assert.equal(version,jointCov?'upper-random-jointcov-20261213':model?'upper-random-signals-20261213':omit?'upper-random-omit-20261213':drift?'upper-random-drift-20261212':directional?'upper-random-directional-20261212':formation?'upper-random-formation-20261212':'upper-random-field-20261212');
    for(const [record,arm] of [[input,expectedArm],[archived,null],
      [{...input,randomWallReadoutRevision:'upper-random-jointcov-20261213'},jointCov?'field-jointcov':null],
      [{...input,randomWallReadoutRevision:'upper-random-signals-20261213'},model?'field-signals':null],
      [{...input,randomWallReadoutRevision:'upper-random-omit-20261213'},omit?'field-omit':null],
      [{...input,randomWallReadoutRevision:'upper-random-drift-20261212'},drift?'field-drift':null],
      [{...input,randomWallReadoutRevision:'upper-random-directional-20261212'},directional?'field-directional':null],
      [{...input,randomWallReadoutRevision:randomFormationRevision},formation?'field-formation':null],
      [{...input,randomWallReadoutRevision},previous],
      [{...input,randomWallReadoutRevision:'upper-random-wall-20261212'},formation?'cross-dominant':null]]){
      const replay=experimentSettings(record);
      const worker={postMessage(message){this.init=message;},terminate(){}};
      const client=workerMethod(worker,'guarded',replay,[0,100,-20,50]);
      worker.onmessage({data:{type:'initialized'}});await client.ready;
      assert.equal(worker.init.randomWallReadoutRevision,arm?record.randomWallReadoutRevision:undefined);
      const solver=new EchoComparison({...worker.init,sigmaD:worker.init.sigmaR},[0,100,-20,50],'guarded');
      assert.equal(solver.upperTrained.randomWallReadout,arm);
      assert.equal(solver.protocol.guarded.parameters.randomWallReadout??null,arm);
      assert.equal(solver.protocol.guarded.parameters.poseUpdate.includes('fleet centre'),['field-formation','field-directional','field-drift','field-omit','field-signals','field-jointcov'].includes(arm));
      assert.equal(solver.protocol.guarded.training.includes('5, 10, 25 and 50 steps'),
        arm==='field-drift'||(['field-omit','field-signals','field-jointcov'].includes(arm)&&drift));
      assert.equal(solver.protocol.guarded.parameters.poseUpdate.includes('jointly refine fleet'),arm==='field-jointcov');
      assert.equal(solver.protocol.guarded.parameters.wallFeatures,arm==='field-signals'?model:undefined);
      if(arm==='field-signals')assert.equal(solver.protocol.guarded.parameters.poseUpdate.includes('separate past wall'),omit);
      assert.equal(replay.randomPoseReadoutRevision,rightMethod==='spline-slam'&&vehicles===10?randomPoseReadoutRevision:undefined);
      client.close();solver.close();
    }
    for(const change of [{route:'straight'},{wallSide:'lower',route:undefined},{vehicles:5},{snapshots:99},
      {sigmaP:.1},{sigmaD:.5},{resolution:.5},{roughness:2,lambda0:10},{specular:false},{rightMethod:'wmp'}]) {
      assert.equal(simulatorSettings({...input,...change}).randomWallReadoutRevision,undefined,JSON.stringify(change));
    }
  }
});

test('the auxiliary receiver gets estimated starts once and changes only overlapping wall heights', () => {
  const packets=[];
  const echo={curves:[[[1,4],[3,8]],[[5,9],[6,10]]]};
  const mix=createCrossWall({step(packet) {packets.push(packet);return echo;}});
  const poses=[[0,1],[2,3]], curves=[[[0,2],[2,2],[4,2],[6,2]]];
  const direct={estimatedPoses:poses,curves,supportedCurves:curves,interpolatedCurves:[curves[0].slice(1,3)]};
  const result=mix({t:1,configs:[],slamDirectRanges:[{}],slamAnchorStart:[0,1]},direct);
  assert.deepEqual(packets[0],{t:1,configs:[],slamKnownStarts:poses});
  assert.notEqual(packets[0].slamKnownStarts[0],poses[0]);
  assert.equal(result.estimatedPoses,poses);
  assert.deepEqual(result.curves,[[[0,2],[2,5],[4,2],[6,8]]]);
  assert.equal(result.supportedCurves,result.curves);
  assert.deepEqual(result.interpolatedCurves,[[[2,5],[4,2]]]);
  assert.equal(mix({t:2,configs:[]},direct).curves,result.curves);
  assert.deepEqual(packets[1],{t:2,configs:[]});
  echo.curves=[];
  assert.deepEqual(mix({t:3,configs:[]},direct).curves,curves);
});

test('missing first-frame estimates keep the original Direct result for the whole run', () => {
  const mix=createCrossWall({step(){assert.fail('late survey');}});
  const first={estimatedPoses:[[0,1],null],curves:[]};
  const second={estimatedPoses:[[1,1],[2,3]],curves:[]};
  assert.equal(mix({t:1,configs:[]},first),first);
  assert.equal(mix({t:2,configs:[]},second),second);
});

test('a missing GRU version cannot select a wall model trained on GRU positions', () => {
  const settings=simulatorSettings({...scene,rightMethod:'spline-slam',vehicles:10});
  delete settings.randomPoseReadoutRevision;
  assert.equal(experimentSettings(settings).randomWallReadoutRevision,undefined);
});

test('no reflections or an unregistered fleet leave the native report alone', () => {
  const step=createRandomField(3,true,'field-bounded');
  const report={estimatedPoses:[[1,0],[1,2],[1,4]],curves:[[[0,8],[5,8]]]};
  assert.equal(step({t:1,configs:[]},report),report);
  assert.equal(step({t:2,configs:[]},{...report,estimatedPoses:[null,null,null]}).curves,report.curves);
  assert.deepEqual(createPoseMap().curves(),[]);
});

test('a constant offset has the prescribed confidence gain and preserves support', () => {
  // All kernels vanish. The two head biases imply +1 m and 50% confidence.
  const member={};
  for(const [name,n,k,width] of [['first',20,32,1],['head',2,20,1],
      ...[0,1,2,3].map(i=>['blocks.'+i,20,20,3])]){
    member[name+'.weight']=Array.from({length:n},()=>Array.from({length:k},()=>Array(width).fill(0)));
    member[name+'.bias']=Array(n).fill(0);
  }
  member['head.bias'][0]=3*Math.atanh(1/3);
  const field=createField({mean:Array(32).fill(0),std:Array(32).fill(1),members:[member]});
  const base=[[[-1,10],[5,10],[10,10],[101,10]]],sub=[[[2,10],[7,10]]];
  const rows=[{poses:[[2,0],[8,0],[4,1]],edges:[[0,1,Math.hypot(6,20),1]]}];
  for(const [arm,gain] of [['field-full',1],['field-adaptive',.575],['field-bounded',.4]]){
    const v=field(base,base,rows,3,false,arm,{supportedCurves:base,interpolatedCurves:sub});
    assert.equal(v.curves,v.supportedCurves);
    assert.deepEqual(v.curves[0].map(p=>p[0]),[-1,5,10,101]);
    assert.equal(v.curves[0][0][1],10);
    assert.equal(v.curves[0][3][1],10);
    assert.ok(Math.abs(v.curves[0][1][1]-10-gain)<1e-6);
    assert.ok(Math.abs(v.interpolatedCurves[0][0][1]-10-gain)<1e-6);
  }
  assert.equal(base[0][1][1],10);
});
