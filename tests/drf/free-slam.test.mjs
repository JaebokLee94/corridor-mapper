import test from 'node:test';
import assert from 'node:assert/strict';
import {simulatorPageSettings,simulatorSettings,experimentSettings,slamReceiverSettings} from '../../drf/experiment-settings.mjs';
import {EchoComparison,echoProtocol} from '../../drf/echo-comparison.mjs';
import {workerMethod} from '../../drf/method-client.mjs';
import {geometrySlamRevision,freeSlamRevision,isFreeSlam,isGeometrySlam,recordedMethodName,slamVariantName} from '../../drf/right-methods.mjs';
import {createSceneGeometry,generateSnapshot} from '../../drf/scenario.mjs';
import {receiverWire} from '../../drf/slam-measurements.mjs';
import {truthCacheKey,createTruthCache} from '../../drf/truth-cache.mjs';
import {createScenarioPreparer} from '../../drf/prepare-scenario.mjs';

const routes=[{wallSide:'upper',route:'free'},{wallSide:'upper',route:'random'},
  {wallSide:'upper',route:'straight'},{wallSide:'lower'},{wallSide:'both'}];
const methods=['spline-slam-range','spline-slam'];

async function initPacket(input){
  let packet;
  const worker={postMessage(message){packet=message;this.onmessage({data:{type:'initialized'}});},terminate(){}};
  const client=workerMethod(worker,'guarded',input,[-1,99,-40,40]);
  await client.ready;
  client.close();
  return packet;
}

test('every fresh page run defaults to the geometry model regardless of route and old model metadata',async()=>{
  for(const scene of routes)for(const rightMethod of methods){
    const input=simulatorPageSettings({...scene,rightMethod,vehicles:10,seed:502,snapshots:100,
      slamModel:freeSlamRevision,slamInitialHeading:true,slamForwardOnly:true,directPredict:true,directBank:true});
    const repeat=experimentSettings(input);
    assert.equal(repeat.slamVariant,'geometry');
    assert.equal(repeat.slamModel,geometrySlamRevision);
    assert(isGeometrySlam(repeat)&&!isFreeSlam(repeat));
    assert.equal(repeat.trajectory,input.trajectory);
    assert(!repeat.slamInitialHeading&&!repeat.slamForwardOnly&&!repeat.directBank);
    const {guarded}=echoProtocol(repeat);
    assert.equal(guarded.revision,geometrySlamRevision);
    assert.equal(guarded.slamVariant,'geometry');
    assert.equal(guarded.parameters.motionMemory,0);
    assert(guarded.training && guarded.training!=='None');
    assert.equal(guarded.parameters.wallSide,scene.wallSide);
    assert.equal(recordedMethodName(guarded),slamVariantName(rightMethod));
    const packet=await initPacket(repeat);
    assert.equal(packet.slamModel,geometrySlamRevision);
    assert.deepEqual(Object.keys(packet).sort(),
      ['type','side','vehicles','rightMethod','snapshots','sigmaR','slamModel','wallSide'].sort());
    const model=new EchoComparison({...packet,sigmaD:packet.sigmaR},undefined,'guarded');
    await model.loadModel();
    assert.deepEqual(model.protocol.guarded,guarded);
    assert(!model.upperTrained&&!model.rightCorrection&&!model.slam.directPredictor);
    model.close();
  }
});

test('unversioned recorded motion runs keep the archived receiver on the same measurements',async()=>{
  for(const vehicles of [3,10])for(const rightMethod of methods){
    const raw={wallSide:'upper',rightMethod,vehicles,seed:502,snapshots:100,sigmaD:.4,sigmaP:0,
      roughness:0,lambda0:0,specular:true,resolution:.6,splineInitializer:'spatial-tangent-20261204'};
    const geometry=simulatorPageSettings({...raw,route:'free'});
    const input=experimentSettings({...geometry,slamVariant:'motion',wideFitRevision:undefined});
    const archived=simulatorSettings({...raw,route:'random'});
    assert.equal(input.trajectory,'slam-layered-free');
    assert(!input.slamForwardOnly && !isGeometrySlam(input) && !isFreeSlam(input));
    assert.equal(truthCacheKey(input),truthCacheKey(geometry));
    assert.notEqual(truthCacheKey(input),truthCacheKey(archived));
    assert.deepEqual(slamReceiverSettings(input),{...archived,slamVariant:'motion'});
    const {echoSpline,guarded}=echoProtocol(input);
    assert.deepEqual(echoSpline,echoProtocol(geometry).echoSpline);
    assert.equal(guarded.revision,echoProtocol(archived).guarded.revision);
    assert.equal(recordedMethodName(guarded),slamVariantName(rightMethod,'motion'));
    const init=await initPacket(input);
    assert.equal(init.layeredSlamMode,'random');
    assert(init.randomWallReadoutRevision);
    assert.deepEqual(init,{...await initPacket(archived),slamVariant:'motion'});
    for(const key of ['seed','route','freeRouteRevision','trajectory','domain','wallModel','poses','truth'])assert(!Object.hasOwn(init,key));
    const packets=[geometry,input].map(settings=>{
      const {spans,wallModel}=createSceneGeometry(settings);
      return [1,39,96].map(t=>receiverWire(generateSnapshot(settings,spans,t,wallModel).wire,rightMethod,settings));
    });
    assert.deepEqual(packets[1],packets[0]);
  }
});

test('motion keeps the general learned proposal outside the route-specific model sizes',async()=>{
  for(const rightMethod of methods)for(const [vehicles,snapshots] of [[5,100],[3,101],[10,120]]){
    const input=simulatorPageSettings({rightMethod,vehicles,snapshots,wallSide:'upper',route:'free',slamVariant:'motion'});
    const init=await initPacket(input);
    assert.equal(init.layeredSlamMode,undefined);
    assert.equal(init.slamForwardOnly,true);
    const model=new EchoComparison({...init,sigmaD:init.sigmaR},undefined,'guarded');
    assert.equal(model.protocol.guarded.revision,echoProtocol(input).guarded.revision);
    assert.equal(model.protocol.guarded.name,slamVariantName(rightMethod,'motion'));
    assert.equal(typeof model.slam.poseEstimator.step,'function');
    model.close();
  }
});

test('only legacy replays retain the physical model',()=>{
  const raw={wallSide:'upper',rightMethod:'spline-slam-range',vehicles:3,snapshots:10};
  for(const route of ['free','random']){
    const old=experimentSettings({...raw,route,slamModel:freeSlamRevision});
    assert(isFreeSlam(old) && !isGeometrySlam(old));
    const {guarded}=echoProtocol(old);
    assert.equal(guarded.training,'None');
    assert.match(recordedMethodName(guarded),/no training/);
    assert(isGeometrySlam(simulatorPageSettings(old)));
  }
  assert(!isFreeSlam({...raw,route:'free'}));
  assert(isGeometrySlam(experimentSettings({...raw,route:'free'})));
  assert(isGeometrySlam(simulatorSettings({...raw,route:'free'})));
  assert.throws(()=>simulatorPageSettings({...raw,slamVariant:'untrained'}),/Unknown SLAM variant/);
  assert(!Object.hasOwn(simulatorPageSettings({...raw,rightMethod:'wmp'}),'slamVariant'));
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

test('wall matching has a dedicated range-only worker and no trajectory inputs',async()=>{
  const raw={wallSide:'upper',route:'free',rightMethod:'spline-slam',vehicles:3,snapshots:100,slamVariant:'matching'};
  const cfg=simulatorPageSettings(raw);
  assert.equal(experimentSettings(cfg).slamVariant,'matching');
  assert.equal(echoProtocol(cfg).guarded.name,'EchoSpline-SLAM (No Direct · Wall matching)');
  const packet=await initPacket(cfg);
  assert.deepEqual(Object.keys(packet).sort(),['type','side','vehicles','rightMethod','snapshots','sigmaR','slamModel','wallSide'].sort());
  assert.equal(packet.slamModel,echoProtocol(cfg).guarded.revision);
  const m=new EchoComparison({...packet,sigmaD:packet.sigmaR},undefined,'guarded');
  await m.loadModel();
  assert(m.slam.wallMatcher && !m.upperTrained);
  assert.deepEqual(m.protocol.guarded,echoProtocol(cfg).guarded);
  m.close();
  for(const override of [{route:'random'},{vehicles:10},{rightMethod:'spline-slam-range'}]){
    const other=simulatorPageSettings({...raw,...override});
    assert.equal(other.slamVariant,'geometry');
    assert.equal(other.slamModel,geometrySlamRevision);
  }
});

const wide={scene:'layered',route:'free',wallSide:'upper',vehicles:3,snapshots:100,
  seed:1664,sigmaD:.4,sigmaP:0,roughness:0,lambda0:0,resolution:.6,specular:true};
test('vehicle APs isolate fleet-dependent paths and the estimator receives no route or seed',async()=>{
  const raw={...wide,rightMethod:'spline-slam'},base=simulatorPageSettings(raw);
  assert.deepEqual(simulatorPageSettings({...raw,apMode:'off'}),base);
  const mobile=simulatorPageSettings({...raw,apMode:'mobile'});
  assert.notEqual(truthCacheKey(mobile),truthCacheKey(base));
  assert.notEqual(truthCacheKey(mobile),truthCacheKey({...mobile,vehicles:10}));
  for(const override of [{rightMethod:'spline-slam-range'},{slamVariant:'motion'},{slamVariant:'matching'},
    {route:'straight'},{vehicles:4},{snapshots:99},{apMode:'unknown'}])
    assert.throws(()=>simulatorPageSettings({...raw,apMode:'mobile',...override}),/AP/);
  for(const apMode of ['fixed1','fixed2','mobile']){
    const cfg=simulatorPageSettings({...raw,apMode});
    assert.equal(experimentSettings(cfg).apMode,apMode);
    if(apMode!=='mobile')assert.equal(truthCacheKey(cfg),truthCacheKey(base));
    const init=await initPacket(cfg);
    assert.deepEqual(init,{...await initPacket(base),apMode});
    assert.deepEqual(init,await initPacket(simulatorPageSettings({...raw,apMode,speedProfile:'variable',seed:25})));
    const solver=new EchoComparison({...init,sigmaD:init.sigmaR},undefined,'guarded');
    assert.equal(solver.protocol.guarded.parameters.poseInputs,'starts-echoes-ap');
    assert.deepEqual(solver.protocol.guarded,echoProtocol(cfg).guarded);
    solver.close();
  }
});

test('mobile stop commands survive a cache hit without contaminating ordinary measurements',async()=>{
  const cache=createTruthCache({persistent:null,packaged:null}),prepare=createScenarioPreparer({cache});
  const raw={...wide,seed:2,rightMethod:'spline-slam'},cfg=simulatorPageSettings({...raw,apMode:'mobile'});
  const first=await prepare(cfg),ordinary=await prepare(simulatorPageSettings(raw));
  const second=await prepare(cfg);
  assert.equal(cache.stats().generated,2);
  assert.equal(cache.stats().memory,1);
  assert.deepEqual(first.walls,ordinary.walls);
  assert.deepEqual(first.truth[0].p,ordinary.truth[0].p);
  assert.notDeepEqual(first.truth.at(-1).p,ordinary.truth.at(-1).p);
  assert.deepEqual(second.wire,first.wire);
  assert(ordinary.wire.every(w=>!('slamAP' in w)));
  for(const {t,slamAP} of second.wire){
    assert.deepEqual(slamAP.stopped,second.truth[t-1].apStopped);
    for(const i of slamAP.stopped)assert.deepEqual(second.truth[t-1].p[i],second.truth[t-2].p[i]);
  }
});

test('joint speed training does not expose the speed label to the worker or change the survey',async()=>{
  for(const rightMethod of methods){
    const raw={...wide,rightMethod,slamVariant:'motion'};
    const a=simulatorPageSettings(raw),b=simulatorPageSettings({...raw,speedProfile:'variable'});
    assert.equal(a.wideFitRevision,'wide-fit-20261213');
    assert.equal(experimentSettings(a).wideFitRevision,a.wideFitRevision);
    const init=await initPacket(a);
    assert.deepEqual(init,await initPacket(b));
    assert.deepEqual(init,await initPacket(simulatorPageSettings({...raw,sigmaP:.5,echoKnotM:4})));
    for(const k of ['seed','speedProfile','trajectory','route','freeRouteRevision','exitPriorFrame','domain','slamForwardOnly'])assert(!(k in init),k);
    const c=new EchoComparison({...init,sigmaD:init.sigmaR},undefined,'guarded');
    assert.deepEqual(c.protocol.guarded,echoProtocol(a).guarded);
    assert(!c.rightCorrection && !c.upperTrained);
    const {spans,wallModel}=createSceneGeometry(a);
    for(let t=1;t<=6;t++){
      const {wire,truth}=generateSnapshot(a,spans,t,wallModel);
      const packet=receiverWire(wire,rightMethod,a);
      const out=await c.stepSide('guarded',packet);
      assert.equal(out.estimatedPoses.length,3);
      assert(out.estimatedPoses.flat().every(Number.isFinite));
      assert.equal(out.mapUpdated,t===5);
      if(t===1){
        assert.deepEqual(out.anchorWorld,truth.p[0]);
        if(rightMethod==='spline-slam')assert.deepEqual(out.knownStartsWorld,truth.p);
        else assert(!out.knownStartsWorld);
      }
    }
    c.close();
    for(const overrides of [{vehicles:5},{snapshots:101},{sigmaD:.5},{resolution:0},{route:'random'},
        {slamVariant:'geometry'},{routeRevision:'vehicle-paths-v3'}])
      assert.equal(simulatorPageSettings({...raw,...overrides}).wideFitRevision,undefined);
  }
});

test('random route calibration selects only fitted receivers and retains the left reference',async()=>{
  for(const vehicles of [3,10])for(const id of ['gat','gat-range-fit','wmp','spline-cnn-fast','pair-gbdt','pair-ridge','pair-extra-trees']){
    const a=simulatorPageSettings({...wide,vehicles,rightMethod:id});
    const init=await initPacket(a);
    assert.equal(init.wideFitRevision,'wide-fit-20261213');
    const base=echoProtocol({...a,wideFitRevision:undefined}),live=echoProtocol(a);
    assert.deepEqual(live.echoSpline,base.echoSpline);
    const switched=!id.startsWith('pair') || (vehicles===10 && id!=='pair-ridge');
    assert.equal(live.guarded.revision.includes('wide-fit'),switched,id);
    assert.equal(live.guarded.revision,echoProtocol({...init,sigmaD:init.sigmaR}).guarded.revision);
  }
});
