import test from 'node:test';
import assert from 'node:assert/strict';
import {hasDenseInitialEcho} from '../../drf/upper-trained/general/dense-initial-echo.mjs';
import {denseEchoPoseRevision, independentPoseRevision} from '../../drf/near-echo-revision.mjs';
import {experimentSettings, simulatorSettings} from '../../drf/experiment-settings.mjs';
import {EchoComparison} from '../../drf/echo-comparison.mjs';
import {workerMethod} from '../../drf/method-client.mjs';

const starts = [[0,0],[2,0],[4,0]];
const paths = n => Array.from({length:n},(_,k)=>({dHat:10+3*k}));
const pairs = n => [[1,2],[1,3],[2,3]].map(([i,j])=>({i,j,paths:paths(n)}));
const frame = n => ({t:1,slamKnownStarts:starts,configs:pairs(n)});

test('a majority of all surveyed pairs must have seven distinguishable feasible returns',()=>{
  assert.equal(hasDenseInitialEcho(frame(6),.4),false);
  assert.equal(hasDenseInitialEcho(frame(7),.4),true);
  const partial=frame(7);partial.configs.pop();
  assert.equal(hasDenseInitialEcho(partial,.4),true);
  partial.configs.pop();
  assert.equal(hasDenseInitialEcho(partial,.4),false);
  const noisy=frame(7);
  for(const row of noisy.configs)row.paths.forEach(p=>p.sigmaD=1);
  assert.equal(hasDenseInitialEcho(noisy,.4),false);
  const infeasible=frame(6);
  for(const row of infeasible.configs)row.paths.unshift({dHat:2});
  assert.equal(hasDenseInitialEcho(infeasible,.4),false);
});

test('the isolated worker and live settings select the same range-only policy; an archived model keeps its profile',async()=>{
  const input=simulatorSettings({scene:'layered',wallSide:'upper',rightMethod:'spline-slam',route:'straight',vehicles:3,snapshots:2});
  let init;
  const worker={postMessage(message){init=message;queueMicrotask(()=>worker.onmessage({data:{type:'initialized',requestId:message.requestId}}));},terminate(){}};
  const client=workerMethod(worker,'guarded',input,[0,100]);await client.ready;client.close();
  assert.equal(init.independentPoseRevision,denseEchoPoseRevision);
  assert.equal(Object.hasOwn(init,'sigmaM'),false);
  const replay=experimentSettings({...input,independentPoseRevision});
  assert.equal(replay.independentPoseRevision,independentPoseRevision);
  for(const inputMode of [input,{...init,sigmaD:init.sigmaR}]) {
    for(const n of [6,7]){
      const receiver=new EchoComparison(inputMode,[0,100],'guarded');await receiver.loadModel({useGpu:false});
      try {
        const profile=n===7?'physical-wall':'temporal';
        assert.equal((await receiver.stepSide('guarded',frame(n))).echoRecovery,profile);
        assert.equal((await receiver.stepSide('guarded',{t:2,configs:pairs(13-n)})).echoRecovery,profile);
      } finally {receiver.close();}
    }
  }
  for(const options of [{route:'random'}, {rightMethod:'spline-slam-range'}, {sigmaD:0.8}])
    assert.equal(simulatorSettings({...input,...options}).independentPoseRevision,independentPoseRevision);
});
