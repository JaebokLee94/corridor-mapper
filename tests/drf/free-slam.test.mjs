import test from 'node:test';
import assert from 'node:assert/strict';
import {simulatorPageSettings,experimentSettings} from '../../drf/experiment-settings.mjs';
import {EchoComparison,echoProtocol} from '../../drf/echo-comparison.mjs';
import {workerMethod} from '../../drf/method-client.mjs';
import {freeSlamRevision,recordedMethodName} from '../../drf/right-methods.mjs';
import {createSceneGeometry,generateSnapshot} from '../../drf/scenario.mjs';
import {receiverWire} from '../../drf/slam-measurements.mjs';

const routes=[{wallSide:'upper',route:'free'},{wallSide:'upper',route:'random'},
  {wallSide:'upper',route:'straight'},{wallSide:'lower'},{wallSide:'both'}];
const methods=['spline-slam-range','spline-slam'];

test('every fresh page run isolates the physical receiver from route and old model metadata',async()=>{
  for(const scene of routes)for(const rightMethod of methods){
    const input=simulatorPageSettings({...scene,rightMethod,vehicles:10,seed:502,snapshots:100,
      slamInitialHeading:true,slamForwardOnly:true,directPredict:true,directBank:true});
    const repeat=experimentSettings(input);
    assert.equal(repeat.slamModel,freeSlamRevision);
    assert.equal(repeat.trajectory,input.trajectory);
    assert(!repeat.slamInitialHeading&&!repeat.slamForwardOnly&&!repeat.directBank);
    const {guarded}=echoProtocol(repeat);
    assert.equal(guarded.training,'None');
    assert.equal(guarded.parameters.motionMemory,0);
    assert.equal(guarded.parameters.wallSide,scene.wallSide);
    assert.match(recordedMethodName(guarded),/no training/);
    let packet;
    const worker={postMessage(message){packet=message;this.onmessage({data:{type:'initialized'}});},terminate(){}};
    const client=workerMethod(worker,'guarded',repeat,[-1,99,-40,40]);
    await client.ready;
    assert.deepEqual(Object.keys(packet).sort(),
      ['type','side','vehicles','rightMethod','echoKnotM','echoSupportM','snapshots','sigmaR','slamModel','wallSide'].sort());
    const model=new EchoComparison({...packet,sigmaD:packet.sigmaR},undefined,'guarded');
    await model.loadModel();
    assert.deepEqual(model.protocol.guarded,guarded);
    assert(!model.upperTrained&&!model.rightCorrection&&!model.slam.directPredictor);
    assert(!(model.slam.echo??model.slam).predict);
    model.close();client.close();
  }
});

test('identical receiver packets yield identical estimates even if a different drive was selected',async()=>{
  for(const rightMethod of methods){
    const base={scene:'layered',wallSide:'upper',rightMethod,vehicles:3,snapshots:10,roughness:0,lambda0:0};
    const input=simulatorPageSettings({...base,route:'free',seed:502});
    const other=simulatorPageSettings({...base,route:'straight',seed:91});
    const {domain,spans,wallModel}=createSceneGeometry(input);
    const solvers=[input,other].map(x=>new EchoComparison(x,domain,'guarded'));
    for(const m of solvers)await m.loadModel();
    for(let t=1;t<=10;t++){
      const {wire}=generateSnapshot(input,spans,t,wallModel);
      const packet=receiverWire(wire,rightMethod,input);
      const [a,b]=await Promise.all(solvers.map(m=>m.stepSide('guarded',structuredClone(packet))));
      assert.deepEqual(a.estimatedPoses,b.estimatedPoses);
      assert.deepEqual(a.curves,b.curves);
    }
    for(const m of solvers)m.close();
  }
});

test('a flat reflector leaves arbitrary common tangential motion unobservable',()=>{
  // For y=10, the image of (x,y) is (x,20-y). All contacts are inside [0,100].
  function ranges(dx){
    const poses=[[10+dx,1],[14+dx,2],[17+dx,-2]];
    return [[0,1],[0,2],[1,2]].map(([i,j])=>{
      const [a,b]=poses[i],[x,y]=poses[j];
      return [Math.hypot(a-x,b-y),Math.hypot(a-x,20-b-y)];
    });
  }
  for(const offset of [0,3,6,6,4,1,-2])assert.deepEqual(ranges(offset),ranges(0));
});
