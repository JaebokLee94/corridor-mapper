import test from 'node:test';
import {createCrossWall} from '../../drf/upper-trained/general/cross-wall.mjs';
import assert from 'node:assert/strict';
import {EchoComparison} from '../../drf/echo-comparison.mjs';
import {experimentSettings, simulatorSettings} from '../../drf/experiment-settings.mjs';
import {workerMethod} from '../../drf/method-client.mjs';
import {randomPoseReadoutRevision, randomWallReadoutRevision} from '../../drf/near-echo-revision.mjs';

const scene = {scene:'layered', wallSide:'upper', route:'random', snapshots:100, sigmaP:0, sigmaD:.4,
  roughness:0, lambda0:0, resolution:.6, specular:true};
const cases = [
  ['spline-slam',3,null], ['spline-slam-range',3,null],
  ['spline-slam',10,null], ['spline-slam-range',10,'cross-dominant']
];

test('new random-wall runs and worker replays select the versioned wall model independently of pose', async () => {
  for(const [rightMethod,vehicles,expectedArm] of cases) {
    const input=simulatorSettings({...scene,rightMethod,vehicles});
    const {randomWallReadoutRevision:version,...archived}=input;
    assert.equal(version,expectedArm?randomWallReadoutRevision:undefined);
    for(const [record,arm] of [[input,expectedArm],[archived,null]]){
      const replay=experimentSettings(record);
      const worker={postMessage(message){this.init=message;},terminate(){}};
      const client=workerMethod(worker,'guarded',replay,[0,100,-20,50]);
      worker.onmessage({data:{type:'initialized'}});await client.ready;
      assert.equal(worker.init.randomWallReadoutRevision,arm?randomWallReadoutRevision:undefined);
      const solver=new EchoComparison({...worker.init,sigmaD:worker.init.sigmaR},[0,100,-20,50],'guarded');
      assert.equal(solver.upperTrained.randomWallReadout,arm);
      assert.equal(solver.protocol.guarded.parameters.randomWallReadout??null,arm);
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
