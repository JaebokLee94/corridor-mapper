import {denseEchoPoseRevision,nearEchoRevision,independentPoseRevision,previousIndependentPoseRevision} from '../../drf/near-echo-revision.mjs';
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
    const revision=rightMethod==='spline-slam'?denseEchoPoseRevision:independentPoseRevision;
    assert.equal(model(live).revision,independentPoseRevision);
    assert.equal(model(live).baseRevision,current);
    const archived=experimentSettings({...live,independentPoseRevision:previousIndependentPoseRevision});
    assert.equal(model(archived).revision,previousIndependentPoseRevision);
    assert.equal(new EchoComparison(archived,[0,100],'guarded').upperTrained.temporalRangeFit,false);
    assert.equal(model({...worker,fleetMotionRevision:closeFleetMotionRevision}).revision,current);
    assert.equal(model(worker).revision,upperEstimatorRevision);
    assert.equal(model({...live,fleetMotionRevision:undefined}).revision,previousUpperEstimatorRevision);
    const straight=simulatorSettings({...options,route:'straight'});
    assert.equal(model(straight).revision,revision);
    assert.equal(model(straight).baseRevision,current);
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
          const dense=rightMethod==='spline-slam' && route==='straight';
          assert.equal(engine.protocol.guarded.revision,dense?denseEchoPoseRevision:independentPoseRevision);
          assert.equal(engine.protocol.guarded.baseRevision,rightMethod==='spline-slam-range'?nearDirectRevision:lateral?nearEchoRevision:upperEstimatorRevision);
          assert.equal(engine.upperTrained.closeFleet,lateral);
          await engine.loadModel({useGpu:false});
          assert.equal(typeof engine.slam.step,'function');
          assert.equal(engine.upperTrained.independentMotionFit,true);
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
      assert.equal(echoProtocol(encoded).guarded.revision,independentPoseRevision);
      assert.equal(echoProtocol(encoded).guarded.baseRevision,nearEchoRevision);
    }
    let init;
    const worker={postMessage(m){init=m;},terminate(){}};
    const method=workerMethod(worker,'guarded',server,[0,100]);
    assert.equal(init.echoPoseRevision,nearEchoRevision);
    assert.equal(init.independentPoseRevision,independentPoseRevision);
    assert.equal(echoProtocol(init).guarded.revision,independentPoseRevision);
    assert.equal(echoProtocol(init).guarded.baseRevision,nearEchoRevision);
    for(const key of ['seed','speedProfile','walls','truth'])assert.equal(Object.hasOwn(init,key),false);
    worker.onmessage({data:{type:'initialized'}}); await method.ready; method.close();
    for (const archived of [{...input,independentPoseRevision:undefined,echoPoseRevision:undefined},{...input,fleetMotionRevision}]) {
      const replay=experimentSettings(archived);
      assert.equal(replay.echoPoseRevision,undefined);
      assert.equal(echoProtocol(replay).guarded.revision,upperEstimatorRevision);
    }
  }
});

test('Direct corrections preserve forward motion when a measured edge drops or registration starts late', async () => {
  const {createIndependentDirect}=await import('../../drf/upper-trained/general/spaced-direct/independent/index.mjs');
  for(const n of [3,10]) {
    const poses=Array.from({length:n},(_,i)=>[2*i,-i]), ranges=[],configs=[];
    for(let i=1;i<=n;i++)for(let j=i+1;j<=n;j++) {
      ranges.push({i,j,dHat:Math.hypot(2*(i-j),i-j)});
      configs.push({i,j,paths:[{dHat:40+i+j}]});
    }
    const full={configs,slamDirectRanges:ranges};
    const late=await createIndependentDirect(n,'random');
    assert.equal(late.step({t:2,...full},poses),null);
    const model=await createIndependentDirect(n,'random');
    const a=model.step({t:1,...full,slamAnchorStart:poses[0]},poses);
    const b=model.step({t:2,configs,slamDirectRanges:ranges.slice(1)},poses);
    assert.ok(b.every(([x],i)=>Number.isFinite(x) && x>=a[i][0]));
  }
});
