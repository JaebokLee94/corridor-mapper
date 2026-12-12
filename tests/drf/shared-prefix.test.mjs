import test from 'node:test';
import assert from 'node:assert/strict';
import {simulatorSettings} from '../../drf/experiment-settings.mjs';
import {Worker} from 'node:worker_threads';
import {workerMethod} from '../../drf/method-client.mjs';
import {createRunEngine} from '../../drf/run-engine.mjs';
import { EchoComparison, estimateFinalMaps, needsMultiscaleRecovery, sharesKnownSpline } from '../../drf/echo-comparison.mjs';

function comparison(shared=true){
  const estimator=Object.create(EchoComparison.prototype);
  estimator.id='spline-cnn-fast';estimator.spline={};estimator.fixedSpline=shared?estimator.spline:{};
  return estimator;
}

test('combined shared prefixes retain their left owner without duplicating right time or GPU calls',async()=>{
  for(const asyncLeft of [false,true])for(const asyncRight of [false,true])for(const prefixGpu of [false,true]){
    const estimator=comparison(),fit={heights:[1,2]},curves=[[[0,1],[1,2]]];
    const left={fit,curves,candidates:[],ms:21,backend:prefixGpu?'WebGPU + CPU':'CPU',
      gpuCalls:prefixGpu?18:0,gpuCallsThisStep:prefixGpu?3:0};
    const right={curves,candidates:[],ms:4,backend:'CPU',gpuCalls:0,gpuCallsThisStep:0};
    let leftCalls=0,rightCalls=0;
    estimator.stepLeft=(_wire,details)=>{leftCalls++;assert.equal(details,true);return asyncLeft?Promise.resolve(left):left;};
    estimator.stepRight=(_wire,prefix)=>{rightCalls++;assert.equal(prefix,left);assert.equal(prefix.fit,fit);return asyncRight?Promise.resolve(right):right;};
    const result=await estimator.step({t:1});
    assert.equal(leftCalls,1);assert.equal(rightCalls,1);assert.equal(result.echoSpline,left);
    assert.equal(result.guarded,right);assert.equal(result.guarded.curves,curves);assert.equal(result.guarded.ms,4);
    assert.equal(result.guarded.backend,'CPU');assert.equal(result.guarded.gpuCalls,0);assert.equal(result.guarded.gpuCallsThisStep,0);
    if(prefixGpu)assert.deepEqual(result.sharedPrefix,{owner:'echoSpline',backend:left.backend,ownerMs:21,
      reusedGpuCallsThisStep:prefixGpu?3:0,reusedGpuCallsTotal:prefixGpu?18:0,
      includedInRightMs:false,includedInRightGpuCalls:false});
    else assert.equal(Object.hasOwn(result,'sharedPrefix'),false);
    assert.equal(Object.hasOwn(right,'sharedPrefix'),false);
    assert.equal(Object.hasOwn(result.echoSpline,'fit'),false);
  }
});

test('nonshared combined and independent side results retain their original objects and counters',async()=>{
  const estimator=comparison(false),left={ms:20,backend:'WebGPU + CPU',gpuCalls:8,gpuCallsThisStep:2},
    right={ms:7,backend:'CPU',gpuCalls:0,gpuCallsThisStep:0};
  estimator.stepLeft=()=>left;
  estimator.stepRight=(_wire,shared)=>{assert.equal(shared,undefined);return right;};
  const combined=await estimator.step({t:1});
  assert.equal(combined.echoSpline,left);assert.equal(combined.guarded,right);
  assert.equal(estimator.stepSide('echoSpline',{t:2}),left);
  assert.equal(estimator.stepSide('guarded',{t:2}),right);
  assert.equal(Object.hasOwn(right,'sharedPrefix'),false);assert.equal(right.ms,7);assert.equal(right.gpuCalls,0);
});


const current={scene:'layered',wallSide:'upper',vehicles:3,route:'random',snapshots:9,rightMethod:'spline-cnn-fast',
  sigmaP:0,sigmaD:.4,specular:true,roughness:0,lambda0:0,computeDevice:'cpu'};

function echoPacket(t){
  const poses=[[t,1],[t+2,-1],[t+5,2]],configs=[];
  for(let i=0;i<3;i++)for(let j=i+1;j<3;j++){
    const a=poses[i],b=poses[j],dHat=Math.hypot(a[0]-b[0],16-a[1]-b[1]);
    configs.push({i:i+1,j:j+1,pHat_i:a,pHat_j:b,Sigma_i:[0,0,0],Sigma_j:[0,0,0],paths:[{dHat,sigmaD:.4}]});
  }
  return {t,configs};
}

test('one fit feeds both current upper-wall readouts and preserves every standalone curve',async()=>{
  for(const route of [undefined,'straight','random'])for(const vehicles of [3,10]){
    const opts=simulatorSettings({...current,route,vehicles});
    assert.equal(sharesKnownSpline(opts),true);
    assert.equal(sharesKnownSpline({...opts,echoSupportM:5}),false);
    assert.equal(sharesKnownSpline({...opts,rightMethod:'spline-slam'}),false);
  }
  const opts=simulatorSettings(current),domain=[0,30,-6,20];
  const both=new EchoComparison(opts,domain),left=new EchoComparison(opts,domain,'echoSpline'),
    right=new EchoComparison(opts,domain,'guarded');
  assert.equal(both.sharedCompact,true);
  assert.equal(both.fixedSpline,both.spline);
  const seen=[],estimate=both.spline.estimate.bind(both.spline);
  both.spline.estimate=details=>{seen.push(details);return estimate(details);};
  let nonempty=0;
  try{
    for(let t=1;t<=9;t++){
      const wire=echoPacket(t),pair=await both.step(wire);
      assert.deepEqual(pair.echoSpline.curves,(await left.stepSide('echoSpline',wire)).curves);
      assert.deepEqual(pair.guarded.curves,(await right.stepSide('guarded',wire)).curves);
      assert.equal(pair.echoSpline.fit,undefined);
      if(pair.guarded.curves.length)nonempty++;
    }
    assert.ok(nonempty);
    assert.deepEqual(seen,['compact',false,false,false,'compact',false,false,false,'compact']);
  }finally{both.close();left.close();right.close();}
});

test('multiscale recovery requires a strict majority of physically distinct returned ranges',()=>{
  const packet=(...rs)=>({a:[0,0],b:[3,4],rs});
  const single=packet(4,5,8),multiple=packet(8,12),near=packet(8,9);
  for(const obs of [[],[packet(4,5)],[single],[near],[single,multiple]])
    assert.equal(needsMultiscaleRecovery(obs,.4),false);
  assert.equal(needsMultiscaleRecovery([packet(4),single,multiple,multiple],.4),true);
  assert.equal(needsMultiscaleRecovery([multiple],1),false);
  assert.equal(needsMultiscaleRecovery([packet(8,8)],0),false);
});

test('a measured prefix switches recovery heads equally for shared, standalone and final maps',async()=>{
  const opts=simulatorSettings(current),domain=[0,30,-6,20];
  const wires=Array.from({length:9},(_,i)=>{
    const wire=echoPacket(i+1);
    if(i>=1)for(const c of wire.configs)c.paths.push({...c.paths[0],dHat:c.paths[0].dHat+8});
    return wire;
  });
  const both=new EchoComparison(opts,domain),solo=new EchoComparison(opts,domain,'guarded');
  try{
    await Promise.all([both.loadModel(),solo.loadModel()]);
    assert.equal(both.cnn.weights['start.weight'].shape[2],23);
    let last;
    for(const wire of wires){
      last=await both.step(wire);
      const separate=await solo.stepSide('guarded',wire);
      assert.equal(last.guarded.recoveryReadout,wire.t>=5?'multiscale':'compact');
      assert.equal(last.guarded.backend,[5,9].includes(wire.t)?'CPU WASM':'CPU');
      assert.equal(last.guarded.recoveryReadout,separate.recoveryReadout);
      assert.deepEqual(last.guarded.curves,separate.curves);
    }
    const final=await estimateFinalMaps(opts,domain,wires);
    assert.equal(final.guarded.recoveryReadout,'multiscale');
    assert.deepEqual(final.guarded.curves,last.guarded.curves);
    assert.deepEqual(final.echoSpline.curves,last.echoSpline.curves);
    const reference=await estimateFinalMaps({...opts,upperMapRevision:undefined},domain,wires);
    assert.deepEqual(final.echoSpline.curves,reference.echoSpline.curves);
    assert.deepEqual(final.guarded.curves,reference.guarded.curves);
  }finally{both.close();solo.close();}
});

test('shared device metadata attributes neural initialization and failure only to recovery',()=>{
  const both=new EchoComparison(simulatorSettings(current),[0,30,-6,20]);
  try{
    both.cnn={gpu:{adapterInfo:{vendor:'neural'},close(){}}};
    both.splineGpu={adapterInfo:{vendor:'spline'},destroy(){}};
    both.gpuFallbackReason='neural stage';
    assert.deepEqual(both.deviceInfo('echoSpline'),{requested:'cpu',splineGpu:true,neuralGpu:false,
      densityGpu:false,adapter:{vendor:'spline'},fallbackReason:null});
    assert.equal(both.deviceInfo('guarded').neuralGpu,true);
    assert.equal(both.deviceInfo('guarded').adapter.vendor,'neural');
    assert.equal(both.deviceInfo('guarded').fallbackReason,'neural stage');
  }finally{both.close();}
});

test('shared live worker steps exactly once per prefix through single step, resume and close',async()=>{
  const input=simulatorSettings({...current,snapshots:3}),messages=[],opened=[],steps=[],closed=[];
  const wire=[1,2,3].map(echoPacket),domain=[0,25,-6,20];
  const scene={input,wire,domain,walls:[[[0,8],[25,8]]],truth:wire.map(()=>({configs:[]}))};
  const engine=createRunEngine({emit:m=>messages.push(m),prepare:async()=>scene,yieldTask:()=>Promise.resolve(),
    createFieldClient:()=>({step:({t})=>({t}),close(){}}),
    createMethod:side=>{
      opened.push(side);
      return {step:packet=>{
        steps.push(packet.t);
        return {echoSpline:{candidates:[],curves:[],ms:2},guarded:{candidates:[],curves:[],ms:1}};
      },close:()=>closed.push(side)};
    }});
  await engine.command({type:'start',requestId:1,input,single:true});
  assert.equal(messages.at(-1).mode,'paused');
  await engine.command({type:'step',requestId:1});
  assert.equal(messages.at(-1).next,2);
  await engine.command({type:'resume',requestId:1});
  assert.equal(messages.at(-1).mode,'done');
  assert.deepEqual(opened,[undefined]);
  assert.deepEqual(closed,opened);
  assert.deepEqual(steps,[1,2,3]);
  for(const side of ['echoSpline','guarded'])
    assert.deepEqual(messages.filter(m=>m.type==='method-frame' && m.side===side).map(m=>m.t),steps);
  assert.deepEqual(messages.filter(m=>m.type==='frame').map(m=>m.next),steps);
});


test('node comparison worker and final-only sweep preserve both distinct wall outputs',async()=>{
  const opts=simulatorSettings(current),domain=[0,30,-6,20],wires=Array.from({length:9},(_,i)=>echoPacket(i+1));
  const worker=new Worker(new URL('../../tools/simulation-worker.mjs',import.meta.url),{workerData:{mode:'estimator'}});
  const client=workerMethod(worker,undefined,opts,domain),solo=new EchoComparison(opts,domain,'guarded');
  try{
    await client.ready;
    let live,standalone;
    for(const wire of wires){
      live=await client.step(wire);
      standalone=await solo.stepSide('guarded',wire);
      assert.deepEqual(live.guarded.curves,standalone.curves);
      assert.equal(live.guarded.sharedSplineOwner,'echoSpline');
      assert.equal(live.guarded.device.requested,'cpu');
    }
    const final=await estimateFinalMaps(opts,domain,wires);
    assert.deepEqual(final.echoSpline.curves,live.echoSpline.curves);
    assert.deepEqual(final.guarded.curves,standalone.curves);
  }finally{client.close();solo.close();}
});
