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
          assert.equal(engine.protocol.guarded.revision,rightMethod==='spline-slam-range'?nearDirectRevision:upperEstimatorRevision);
          await engine.loadModel({useGpu:false});
          assert.equal(typeof engine.slam.step,'function');
          const temporal=engine.protocol.guarded.parameters.poseUpdate.includes('temporal convolution');
          assert.equal(temporal,rightMethod==='spline-slam-range' && route==='random' && vehicles===10);
        } finally {engine.close();}
      }
    }
  }
});
