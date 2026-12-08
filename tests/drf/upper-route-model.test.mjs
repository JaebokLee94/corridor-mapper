import {nearEchoRevision} from '../../drf/near-echo-revision.mjs';
import {workerMethod} from '../../drf/method-client.mjs';
import test from 'node:test';
import assert from 'node:assert/strict';
import {EchoComparison,echoProtocol} from '../../drf/echo-comparison.mjs';
import {simulatorSettings,experimentSettings} from '../../drf/experiment-settings.mjs';
import {fleetMotionRevision,closeFleetMotionRevision} from '../../drf/paper-preset.mjs';
import {upperEstimatorRevision,previousUpperEstimatorRevision,upperRouteRevision} from '../../drf/upper-route-revision.mjs';
import {nearDirectRevision} from '../../drf/near-direct-revision.mjs';

test('new upper curved runs and their isolated worker use the same refitted model; older recordings retain their receiver',()=>{
  for(const rightMethod of ['spline-slam','spline-slam-range']) {
    const options={scene:'layered',wallSide:'upper',route:'random',vehicles:3,snapshots:100,rightMethod};
    const live=simulatorSettings(options);
    const current=rightMethod==='spline-slam-range'?nearDirectRevision:upperEstimatorRevision;
    const model=input=>echoProtocol(input).guarded;
    const worker={rightMethod,vehicles:3,snapshots:100,slamForwardOnly:true,
      layeredSlamMode:'random',slamRouteModel:upperRouteRevision,fleetMotionRevision};
    assert.equal(live.fleetMotionRevision,closeFleetMotionRevision);
    assert.equal(model(live).revision,current);
    assert.equal(model({...worker,fleetMotionRevision:closeFleetMotionRevision}).revision,current);
    assert.equal(model(worker).revision,upperEstimatorRevision);
    assert.equal(model({...live,fleetMotionRevision:undefined}).revision,previousUpperEstimatorRevision);
    const straight=simulatorSettings({...options,route:'straight'});
    assert.equal(model(straight).revision,current);
    assert.equal(model({...worker,layeredSlamMode:'straight',slamRouteModel:undefined}).revision,upperEstimatorRevision);
    assert.notEqual(model({...straight,fleetMotionRevision:undefined}).revision,upperEstimatorRevision);
    assert.equal(model(live).parameters.knownInitialHeading,false);
    assert.equal(model(live).parameters.knownStartVehicles,rightMethod==='spline-slam'?'all':'reference-only');
    for(const routeRevision of ['independent-paths-v1','vehicle-paths-v2']) {
      const recording=experimentSettings({...live,routeRevision});
      assert.equal(model(recording).revision,'independent-upper-20261207');
    }
  }
});

test('all spaced simulator configurations can load their full inference module graph',async()=>{
  for(const route of [undefined,'random','straight']){
    for(const vehicles of [3,10]){
      for(const rightMethod of ['spline-slam','spline-slam-range']){
        const input=simulatorSettings({scene:'layered',wallSide:'upper',route,vehicles,snapshots:2,rightMethod});
        const engine=new EchoComparison(input,[0,100],'guarded');
        try {
          const lateral=rightMethod==='spline-slam' && vehicles===10 && route!=='straight';
          assert.equal(engine.protocol.guarded.revision,rightMethod==='spline-slam-range'?nearDirectRevision:lateral?nearEchoRevision:upperEstimatorRevision);
          assert.equal(engine.upperTrained.closeFleet,lateral);
          await engine.loadModel({useGpu:false});
          assert.equal(typeof engine.slam.step,'function');
          const temporal=engine.protocol.guarded.parameters.poseUpdate.includes('temporal convolution');
          assert.equal(temporal,rightMethod==='spline-slam-range' && route==='random' && vehicles===10);
        } finally {engine.close();}
      }
    }
  }
});


test('ten-vehicle echo correction retains its input revision across URL, server normalization and worker routing', async () => {
  for (const route of [undefined, 'random']) {
    const input=simulatorSettings({scene:'layered',wallSide:'upper',rightMethod:'spline-slam',route,vehicles:10,snapshots:100});
    const linked=simulatorSettings(JSON.parse(decodeURIComponent(encodeURIComponent(JSON.stringify(input)))));
    const server=experimentSettings(linked);
    for (const encoded of [input,linked,server]) {
      assert.equal(encoded.echoPoseRevision,nearEchoRevision);
      assert.equal(echoProtocol(encoded).guarded.revision,nearEchoRevision);
    }
    let init;
    const worker={postMessage(m){init=m;},terminate(){}};
    const method=workerMethod(worker,'guarded',server,[0,100]);
    assert.equal(init.echoPoseRevision,nearEchoRevision);
    assert.equal(echoProtocol(init).guarded.revision,nearEchoRevision);
    worker.onmessage({data:{type:'initialized'}}); await method.ready; method.close();
    for (const archived of [{...input,echoPoseRevision:undefined},{...input,fleetMotionRevision}]) {
      const replay=experimentSettings(archived);
      assert.equal(replay.echoPoseRevision,undefined);
      assert.equal(echoProtocol(replay).guarded.revision,upperEstimatorRevision);
    }
  }
});
