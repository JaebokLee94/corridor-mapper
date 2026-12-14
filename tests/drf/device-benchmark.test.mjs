import test from 'node:test';
import assert from 'node:assert/strict';
import {measureSlamWire,receiverWire,withSlamMeasurements} from '../../drf/slam-measurements.mjs';
import {geometrySlamRevision} from '../../drf/right-methods.mjs';
import {experimentSettings} from '../../drf/experiment-settings.mjs';
import { sweepJobs } from '../../drf/sweep.mjs';
import { benchmarkMethods, benchmarkCases, benchmarkPlan, compareWallOutputs, startDeviceBenchmark, expectedGpuStages, benchmarkDisplayRows, summarizeDeviceTrials, sampleBenchmarkFrames } from '../../drf/device-benchmark.mjs';

const base = {scene:'paper-upper',wallSide:'upper',vehicles:3,snapshots:2,seed:538772167};
const scene = {domain:[0,100,-20,50],wire:[{t:1,configs:[]},{t:2,configs:[]}],truth:[],walls:[]};
const evaluator = () => ({step:() => ({interpolation:{rawMap:{mapF1:.8}}})});
function fixture({gpuOffset = 0, gpuActive = true, neural = false} = {}) {
  let live = 0, maximum = 0;
  const calls = [];
  return { calls, get maximum(){ return maximum; }, makeMethod(method,input,domain) {
    assert.equal(Object.hasOwn(input,'truth'),false); assert.equal(Object.hasOwn(input,'wires'),false);
    assert.deepEqual(domain,scene.domain);
    live++; maximum = Math.max(maximum,live);
    const gpu = input.computeDevice === 'gpu', device = {requested:input.computeDevice,splineGpu:gpu&&gpuActive&&input.echoBackend!=='cpu',neuralGpu:gpu&&gpuActive&&neural,densityGpu:false}, row = { method, input, prefixes:[] }; calls.push(row);
    let closed = false;
    return {ready:Promise.resolve(device), async step(wire) {
      row.prefixes.push(wire.t);(row.sensors??=[]).push(Object.keys(wire).sort());
      return {device,ms:gpu?2:4,candidates:[],curves:[[[0,gpu?gpuOffset:0],[1,1]]],backend:gpu&&gpuActive?'WebGPU + CPU':'CPU',gpuCalls:gpu&&gpuActive?wire.t:0};
    },close(){if(!closed){live--;closed=true;}}};
  }};
}

test('matrix freezes seed/duration, crosses 3/10 and simple/rugged, and rotates measured device order', () => {
  const cases = benchmarkCases(base,'matrix');
  assert.deepEqual(cases.map(c=>[c.id,c.input.vehicles,c.input.seed,c.input.snapshots]),[
    ['simple-3',3,538772167,2],['simple-10',10,538772167,2],['rugged-3',3,538772167,2],['rugged-10',10,538772167,2]]);
  for(const rightMethod of ['spline-slam-range']){
    for(const [wallSide,route] of [['upper','free'],['upper','random'],['upper','straight'],['lower'],['both']]){
      const matrix=benchmarkCases({...base,scene:'layered',wallSide,route,speedProfile:'variable',rightMethod},'matrix');
      for(const {input} of matrix){
        assert.equal(input.wallSide,wallSide);
        assert.equal(input.route,route);
        assert.equal(input.trajectory,'slam-layered-'+(route??'forward'));
        assert.equal(input.slamModel,geometrySlamRevision);
        if(route)assert.equal(input.speedProfile,'variable');
        assert.equal(input.slamForwardOnly,undefined);
      }
    }
  }
  const plan = benchmarkPlan(['echoSpline','spline-cnn-fast'],3,true);
  assert.equal(plan.length,20);
  assert.deepEqual(plan.filter(p=>p.method==='spline-cnn-fast'&&p.round===1).map(p=>p.variant.id),['gpu','neural-gpu','cpu']);
  assert.deepEqual(plan.find(p=>p.variant.id==='neural-gpu').variant,{id:'neural-gpu',computeDevice:'gpu',echoBackend:'cpu'});
});

test('only the current CNN is benchmarked; the retired ID cannot start a new trial', () => {
  assert.equal(benchmarkMethods.includes('spline-cnn'),false);
  assert.equal(benchmarkMethods.filter(id=>id.startsWith('spline-cnn')).length,1);
  assert.ok(benchmarkPlan(benchmarkMethods,1,false).every(trial=>trial.method!=='spline-cnn'));
  assert.throws(()=>benchmarkPlan(['spline-cnn'],1,false),/supported methods/);
});

test('current CNN includes all three device variants and rotates their measured order', () => {
  const plan = benchmarkPlan(['spline-cnn-fast'],3,true);
  assert.equal(plan.length,12);
  for(const round of [-1,0]) assert.deepEqual(plan.filter(p=>p.round===round).map(p=>p.variant),[
    {id:'cpu',computeDevice:'cpu'},{id:'gpu',computeDevice:'gpu'},
    {id:'neural-gpu',computeDevice:'gpu',echoBackend:'cpu'},
  ]);
  assert.deepEqual(plan.filter(p=>p.round===1).map(p=>p.variant.id),['gpu','neural-gpu','cpu']);
  assert.deepEqual(plan.filter(p=>p.round===2).map(p=>p.variant.id),['neural-gpu','cpu','gpu']);
});

test('adaptive benchmarking skips unsupported jobs before preparation and counts only scheduled trials',async()=>{
  const method='vehicle-adaptive', input={...base,scene:'layered',route:'random',vehicles:10,leftMethod:method,rightMethod:method};
  const cases=benchmarkCases(input,'matrix');
  for(const methods of [[method],['echoSpline',method]]){
    const f=fixture(), prepared=[];
    const record=await startDeviceBenchmark({cases,methods,repeats:1,warmup:false,
      prepare:async settings=>{prepared.push(settings.vehicles);return scene;},
      makeMethod:f.makeMethod,makeEvaluator:evaluator,page:undefined}).promise;
    assert.equal(record.status,'complete',record.error);
    assert.deepEqual(prepared,methods.length===1?[10,10]:[3,10,3,10]);
    assert.equal(record.protocol.snapshots.length,prepared.length);
    assert.equal(record.total,methods.length===1?4:12);
    assert.equal(record.completed,record.total);
    assert.deepEqual(record.trials.filter(t=>t.method===method).map(t=>[t.caseId,t.variant.id]),[
      ['simple-10','cpu'],['simple-10','gpu'],['rugged-10','cpu'],['rugged-10','gpu']]);
  }
  for(const settings of [base,{...base,scene:'layered',wallSide:'lower',vehicles:10}])
    assert.throws(()=>startDeviceBenchmark({cases:benchmarkCases(settings),methods:[method]}),/10 vehicles/);
});

test('prior pair results remain readable when the methods leave the benchmark menu',()=>{
  const ids=['pair-ridge','pair-gbdt'];
  const summary=ids.map(method=>({caseId:'current',method,device:'cpu',n:1,finalMapF1:.82}));
  assert.deepEqual(benchmarkDisplayRows({summary,trials:[]}).map(row=>row.method),ids);
});

test('benchmark excludes the retired receivers and supplies V1 and measured ranges to both SLAM variants',async()=>{
  for(const id of ['gbdt','spline-slam','pair-ridge','pair-gbdt']){
    assert(!benchmarkMethods.includes(id));
    assert.throws(()=>benchmarkPlan([id],1,false),/supported methods/);
  }
  for(const key of ['leftMethod','rightMethod']){
    const retired={...base,[key]:'spline-slam'};
    assert.throws(()=>benchmarkCases(retired),/retired/);
    assert.throws(()=>sweepJobs(retired,[.4],[0],[1]),/retired/);
  }
  assert.ok(benchmarkMethods.includes('pair-extra-trees'));
  const expected='spline-slam-range',methods=[expected];
  for(const slamVariant of ['geometry','motion']){
    const f=fixture(),preparations=[];
    const cases=benchmarkCases({...base,rightMethod:expected,slamVariant});
    const record=await startDeviceBenchmark({cases,methods,repeats:1,warmup:false,
      prepare:async input=>{
        preparations.push(input.rightMethod);
        const p=[[0,0],[1,2],[3,4]];
        const wire=scene.wire.map((w,k)=>({...w,slamDirectRanges:[],
          ...(k===0?{slamAnchorStart:p[0],slamAnchorHeadingRad:.3}:{})}));
        return {...scene,truth:[{p}],wire};
      },
      makeMethod:f.makeMethod,makeEvaluator:evaluator,page:undefined}).promise;
    assert.equal(record.status,'complete');
    for(const call of f.calls){
      const fields=['configs','slamAnchorStart','slamDirectRanges','t'];
      assert.deepEqual(call.sensors[0],fields);
      assert.deepEqual(call.sensors[1],['configs','slamDirectRanges','t']);
    }
    assert.deepEqual(preparations,[expected]);
    assert.equal(record.cases[0].input.trajectory,'slam-layered-random');
    assert.equal(record.cases[0].input.slamVariant,slamVariant);
    for(const call of f.calls)assert.equal(call.input.slamVariant,slamVariant);
    assert.deepEqual(benchmarkDisplayRows(record).map(row=>row.slamVariant),methods.map(()=>slamVariant));
    assert.ok(!Object.hasOwn(record.cases[0].input,'slamInitialHeading'));
    assert.deepEqual(f.calls.map(call=>[call.input.rightMethod,call.input.computeDevice]),methods.map(id=>[id,'cpu']));
  }
});

test('benchmark runs its own methods independently of the display slots',async()=>{
  const cases=benchmarkCases({...base,leftMethod:'pair-ridge',rightMethod:'echoSpline'});
  const f=fixture();
  const record=await startDeviceBenchmark({cases,methods:['echoSpline'],repeats:1,warmup:false,
    prepare:async()=>scene,makeMethod:f.makeMethod,makeEvaluator:evaluator,page:undefined}).promise;
  assert.equal(record.status,'complete');
  assert.deepEqual(f.calls.map(c=>c.method),['echoSpline','echoSpline']);
  for(const {input} of f.calls)assert(!('leftMethod' in input));
});

test('benchmark follows the right SLAM choice when both variants are displayed',async()=>{
  const cases=benchmarkCases({...base,scene:'layered',route:'free',leftMethod:'spline-slam-range',
    leftSlamVariant:'geometry',rightMethod:'spline-slam-range',slamVariant:'motion'},'matrix');
  const f=fixture();
  const record=await startDeviceBenchmark({cases,methods:['spline-slam-range'],repeats:1,warmup:false,
    prepare:async input=>{
      const p=Array.from({length:input.vehicles},(_,k)=>[0,k]);
      return {...scene,truth:[{p},{p}],wire:scene.wire.map(w=>measureSlamWire(w,p,input,input.rightMethod))};
    },makeMethod:f.makeMethod,makeEvaluator:evaluator,page:undefined}).promise;
  assert.equal(record.status,'complete');
  for(const {method,input} of f.calls){
    assert(!('leftMethod' in input || 'leftSlamVariant' in input));
    assert.equal(method,'spline-slam-range');
    assert.equal(input.slamVariant,'motion');
  }
});

test('replaying physical frames gives Direct the two entrance ranges and V1 alone on the initial frame',()=>{
  const direct='spline-slam-range',input={apMode:'uniform24',seed:74,sigmaD:0},p=[[-2,1],[3,-36],[0,0]];
  const configs=[{i:1,j:2,paths:[{dHat:50}],pHat_i:[0,0],pHat_j:[1,0]}];
  const {wire}=withSlamMeasurements({input,truth:[{p}],wire:[{t:1,configs}]},direct);
  const packet=receiverWire(wire[0],direct,input);
  assert.deepEqual(packet.slamAP.ranges[0],[0,-1,5,12]);
  assert.deepEqual(packet.slamAP.ranges[4],[1,-2,5,12]);
  assert.deepEqual(packet.slamDirectRanges,[{i:1,j:2,dHat:Math.hypot(5,37),sigmaD:0}]);
  assert.deepEqual(packet.slamAnchorStart,p[0]);
  assert(!('slamKnownStarts' in packet));
  assert.deepEqual(receiverWire(packet,direct,input),packet);
  assert.throws(()=>receiverWire({...wire[0],slamAP:{ranges:[[0,-3,5,12]]}},direct,input),/incompatible/);
  assert(!('slamAP' in receiverWire(packet,direct)));
});

test('only SLAM gets single AP and inter-vehicle ranges, starting on the first frame',async()=>{
  const p=[[1,2],[4,6],[8,3]],direct='spline-slam-range';
  const packets=scene.wire.map(w=>({...w,configs:[{i:1,j:2,paths:[],pHat_i:p[0]}]}));
  for(const apMode of ['single','uniform24']){
    const cases=benchmarkCases({...base,snapshots:100,scene:'layered',route:'free',rightMethod:direct,apMode});
    const f=fixture(),received={};
    const record=await startDeviceBenchmark({cases,methods:[direct,'echoSpline'],repeats:1,warmup:false,
      prepare:async input=>({...scene,truth:[{p},{p}],wire:packets.map(w=>measureSlamWire(w,p,input,input.rightMethod))}),
      makeMethod:(method,input,domain)=>{
        const worker=f.makeMethod(method,input,domain);
        return {...worker,step:w=>{(received[method]??=[]).push(w);return worker.step(w);}};
      },makeEvaluator:evaluator,page:undefined}).promise;
    assert.equal(record.status,'complete',record.error);
    for(const {input,method} of f.calls)assert.equal(input.apMode,method==='echoSpline'?undefined:'single');
    const [a,b]=received[direct];
    assert.deepEqual(Object.keys(a).sort(),['configs','slamAP','slamAnchorStart','slamDirectRanges','t']);
    assert.deepEqual(a.slamAnchorStart,p[0]);
    assert.deepEqual(a.configs,[{i:1,j:2,paths:[]}]);
    assert.equal(a.slamAP.ranges.length,6);
    assert(a.slamAP.ranges.every(row=>row[3]===1));
    assert.equal(benchmarkDisplayRows(record).find(row=>row.method===direct).apMode,'single');
    assert.equal(b.slamAP.ranges.length,6);
    assert(!('slamAnchorStart' in b));
    assert(!('slamKnownStarts' in a || 'slamKnownStarts' in b));
    assert(received.echoSpline.every(w=>!('slamAP' in w)));
  }
});

test('benchmark projects single AP readings only to the geometry worker for mixed variants',async()=>{
  const p=[[4,5],[1,2],[5,8]],methods=['spline-slam-range'];
  const leftMethod=methods[0],rightMethod=leftMethod;
  for(const leftSlamVariant of ['motion','geometry']){
    const slamVariant=leftSlamVariant==='motion'?'geometry':'motion';
    const cases=benchmarkCases({...base,scene:'layered',snapshots:100,route:'free',leftMethod,rightMethod,
      leftSlamVariant,slamVariant,apMode:'uniform24'});
    const f=fixture();
    const record=await startDeviceBenchmark({cases,methods,repeats:1,warmup:false,
      prepare:async input=>({...scene,truth:[{p},{p}],wire:scene.wire.map(w=>measureSlamWire(w,p,input,input.rightMethod))}),
      makeMethod:f.makeMethod,makeEvaluator:evaluator,page:undefined}).promise;
    assert.equal(record.status,'complete',record.error);
    for(const {input,sensors} of f.calls){
      const expected=slamVariant;
      assert.equal(input.slamVariant,expected);
      assert.equal(sensors[1].includes('slamAP'),expected==='geometry');
    }
  }
});

test('one benchmark recording supplies each Drive method, AP solver and non-SLAM method only its own sensors',async()=>{
  const direct='spline-slam-range',drive='drive-slam',survey='drive-slam-survey',p=[[4,5],[1,2],[5,8]];
  for(const methods of [[drive],[drive,survey],[survey,drive,direct,'echoSpline'],[direct,drive,survey]]){
    const cases=benchmarkCases({...base,scene:'layered',snapshots:100,route:'free',leftMethod:direct,
      leftSlamVariant:'geometry',rightMethod:drive,apMode:'single'});
    const f=fixture();
    const record=await startDeviceBenchmark({cases,methods,repeats:1,warmup:false,
      prepare:async input=>withSlamMeasurements({...scene,input,truth:[{p},{p}]},input.rightMethod,input),
      makeMethod:f.makeMethod,makeEvaluator:evaluator,page:undefined}).promise;
    assert.equal(record.status,'complete',record.error);
    for(const {method,input,sensors} of f.calls){
      assert(!input.leftMethod);
      assert.equal(input.apMode,method===direct?'single':undefined);
      assert.equal(sensors[0].includes('slamDriveStarts'),method===survey);
      assert.equal(sensors[1].includes('slamDrive'),method===drive||method===survey);
      assert.equal(sensors[1].includes('slamAP'),method===direct);
    }
  }
});

test('archived benchmark inputs preserve their recorded initial course while new cases omit it',async()=>{
  const {generateScenario}=await import('../../drf/scenario.mjs');
  const publicCases=benchmarkCases({...base,rightMethod:'wmp',trajectory:'slam-curved',slamInitialHeading:true});
  const run=await startDeviceBenchmark({cases:publicCases,methods:['spline-slam-range','echoSpline'],
    repeats:1,warmup:false,prepare:generateScenario,makeMethod:fixture().makeMethod,makeEvaluator:evaluator,page:undefined}).promise;
  assert.equal(run.status,'complete');
  assert.equal(run.cases[0].input.trajectory,'slam-layered-random');
  assert.ok(run.cases[0].wires.every(w=>!Object.hasOwn(w,'slamAnchorHeadingRad')));
  assert.ok(!run.cases[0].wires[0].slamKnownStarts && run.cases[0].wires[0].slamAnchorStart);
  for(const [trajectory,heading] of [['slam-upper-forward',true],['slam-upper-varied',true],['slam-curved',true],['slam-curved',false]]){
    const input={...base,rightMethod:'spline-slam-range',trajectory,slamInitialHeading:heading};
    const f=fixture(),record=await startDeviceBenchmark({cases:[{id:'recorded',input:experimentSettings(input)}],methods:['spline-slam-range','echoSpline'],
      repeats:1,warmup:false,prepare:generateScenario,makeMethod:f.makeMethod,makeEvaluator:evaluator,page:undefined}).promise;
    assert.equal(record.status,'complete');
    const [first,second]=record.cases[0].wires;
    assert.equal(Number.isFinite(first.slamAnchorHeadingRad),heading);
    assert.ok(!('slamAnchorHeadingRad' in second));
    for(const trial of f.calls){
      assert.equal(trial.sensors[0].includes('slamAnchorHeadingRad'),heading && trial.method==='spline-slam-range');
      assert.ok(!trial.sensors[1].includes('slamAnchorHeadingRad'));
    }
  }
});

test('mixed comparisons share curved paths and ordinary-only benchmarks reset a saved SLAM path',async()=>{
  for(const methods of [['spline-slam-range','echoSpline'],['echoSpline']]){
    const cases=benchmarkCases({...base,rightMethod:'spline-slam-range'}),f=fixture(),measurements=[];
    const record=await startDeviceBenchmark({cases,methods,repeats:1,warmup:false,
      prepare:async input=>{measurements.push(input);return scene;},makeMethod:f.makeMethod,makeEvaluator:evaluator,page:undefined}).promise;
    assert.equal(record.status,'complete');
    assert.equal(measurements.length,1);
    const trajectory=methods.length>1?'slam-layered-random':undefined;
    assert.equal(measurements[0].trajectory,trajectory);
    assert.equal(record.cases[0].input.trajectory,trajectory);
    for(const {method,input} of f.calls){
      assert.equal(input.trajectory,trajectory);
      assert.equal(input.slamVariant,method==='echoSpline'?undefined:'geometry');
    }
  }
});

test('full production-style prefixes are serial, no truth reaches an estimator, and every output is compared', async () => {
  const f = fixture();
  const record = await startDeviceBenchmark({cases:benchmarkCases(base),methods:['echoSpline'],repeats:3,warmup:true,
    prepare:async()=>scene,makeMethod:f.makeMethod,makeEvaluator:evaluator,page:undefined}).promise;
  assert.equal(record.status,'complete'); assert.equal(f.maximum,1); assert.equal(f.calls.length,8);
  assert.ok(f.calls.every(c=>JSON.stringify(c.prefixes)==='[1,2]'));
  assert.equal(record.cases[0].wireSha256.length,64);
  assert.ok(record.trials.every(t=>t.outputExact&&t.admissible));
  assert.deepEqual(record.summary.map(s=>[s.device,s.n,s.medianMs]),[['cpu',3,8],['gpu',3,4]]);
  assert.equal(record.trials.filter(t=>t.frames).length,2);
  assert.ok(record.trials.every(t=>t.rows.every(r=>r.outputSha256.length===64&&r.parity.exact)));
});

test('GPU wall displacement above 2 mm is retained and rejected before measured repetitions', async () => {
  const f = fixture({gpuOffset:.003});
  const record = await startDeviceBenchmark({cases:benchmarkCases(base),methods:['echoSpline'],repeats:3,warmup:true,
    prepare:async()=>scene,makeMethod:f.makeMethod,makeEvaluator:evaluator,page:undefined}).promise;
  assert.equal(f.calls.filter(c=>c.input.computeDevice==='gpu').length,1);
  const failed = record.trials.find(t=>t.variant.id==='gpu'&&t.status==='complete');
  assert.equal(failed.admissible,false); assert.equal(failed.maxVertexDistanceM,.003); assert.equal(failed.frames.length,2);
  assert.equal(record.trials.filter(t=>t.status==='skipped').length,3);
  assert.deepEqual(record.summary.map(s=>s.device),['cpu']);
});

test('GPU fallback is not reported as GPU speed, and a small curve difference remains explicit', async () => {
  const f = fixture({gpuActive:false});
  const record = await startDeviceBenchmark({cases:benchmarkCases(base),methods:['echoSpline'],repeats:1,warmup:false,
    prepare:async()=>scene,makeMethod:f.makeMethod,makeEvaluator:evaluator,page:undefined}).promise;
  assert.equal(record.summary.some(s=>s.device==='gpu'),false);
  assert.equal(record.trials.find(t=>t.variant.id==='gpu').status,'unavailable');
  const p = compareWallOutputs({curves:[[[0,.001]]]}, {curves:[[[0,0]]]});
  assert.equal(p.exact,false); assert.equal(p.sameCurveShape,true); assert.equal(p.maxVertexDistanceM,.001);
});


test('requested GPU stages and fallback errors are checked throughout each prefix', async () => {
  assert.deepEqual(expectedGpuStages('spline-cnn-fast','cpu'),[]);
  assert.deepEqual(expectedGpuStages('spline-cnn-fast','gpu'),['splineGpu','neuralGpu']);
  assert.deepEqual(expectedGpuStages('spline-cnn-fast','neural-gpu'),['neuralGpu']);
  assert.deepEqual(expectedGpuStages('wmp','gpu'),['densityGpu']);
  const f = fixture();
  const method = (id,input,domain) => {
    const client = f.makeMethod(id,input,domain), step = client.step;
    client.step = async wire => {
      const result = await step(wire);
      if(input.computeDevice === 'gpu' && wire.t === 2) result.device = {...result.device,fallbackReason:'lost device'};
      return result;
    };
    return client;
  };
  const record = await startDeviceBenchmark({cases:benchmarkCases(base),methods:['echoSpline'],repeats:3,warmup:true,
    prepare:async()=>scene,makeMethod:method,makeEvaluator:evaluator,page:undefined}).promise;
  const failed = record.trials.find(t=>t.variant.id==='gpu');
  assert.equal(failed.status,'unavailable'); assert.match(failed.error,/lost device/); assert.equal(failed.frames.length,2);
  assert.equal(record.summary.some(t=>t.device==='gpu'),false);
});

test('fast CNN rejects a missing neural GPU at initialization while accepting neural-only GPU', async () => {
  const f = fixture({neural:true});
  const makeMethod = (id,input,domain) => {
    const client = f.makeMethod(id,input,domain);
    if(input.computeDevice==='gpu' && input.echoBackend!=='cpu')
      client.ready=client.ready.then(device=>({...device,neuralGpu:false}));
    return client;
  };
  const record = await startDeviceBenchmark({cases:benchmarkCases(base),methods:['spline-cnn-fast'],repeats:3,warmup:true,
    prepare:async()=>scene,makeMethod,makeEvaluator:evaluator,page:undefined}).promise;
  assert.equal(record.status,'complete'); assert.equal(f.maximum,1);
  const rejected=record.trials.find(t=>t.variant.id==='gpu');
  assert.equal(rejected.initialized.splineGpu,true); assert.equal(rejected.initialized.neuralGpu,false);
  assert.equal(rejected.status,'unavailable'); assert.match(rejected.error,/GPU stage unavailable: neuralGpu/);
  assert.equal(rejected.rows.length,0);
  assert.equal(record.trials.filter(t=>t.variant.id==='gpu'&&t.status==='skipped').length,3);
  const accepted=record.trials.filter(t=>t.variant.id==='neural-gpu');
  assert.equal(accepted.length,4);
  assert.ok(accepted.every(t=>t.status==='complete'&&t.admissible&&t.backendVerified));
  assert.ok(accepted.every(t=>!t.initialized.splineGpu&&t.initialized.neuralGpu
    &&t.rows.every(row=>!row.device.splineGpu&&row.device.neuralGpu)));
  assert.deepEqual(record.summary.map(t=>[t.device,t.n]),[['cpu',3],['neural-gpu',3]]);
});

test('fast CNN loses GPU eligibility when its neural stage disappears during a prefix', async () => {
  const f = fixture({neural:true});
  const makeMethod = (id,input,domain) => {
    const client = f.makeMethod(id,input,domain), step=client.step;
    client.step=async wire=>{
      const result=await step(wire);
      if(input.computeDevice==='gpu'&&wire.t===2) result.device={...result.device,neuralGpu:false};
      return result;
    };
    return client;
  };
  const record = await startDeviceBenchmark({cases:benchmarkCases(base),methods:['spline-cnn-fast'],repeats:3,warmup:true,
    prepare:async()=>scene,makeMethod,makeEvaluator:evaluator,page:undefined}).promise;
  assert.equal(record.status,'complete'); assert.equal(f.maximum,1);
  for(const variant of ['gpu','neural-gpu']) {
    const rejected=record.trials.find(t=>t.variant.id===variant);
    assert.equal(rejected.initialized.neuralGpu,true); assert.equal(rejected.status,'unavailable');
    assert.match(rejected.error,/GPU stage was lost during an update/);
    assert.equal(rejected.rows.length,2); assert.equal(rejected.rows[0].device.neuralGpu,true);
    assert.equal(rejected.rows[1].device.neuralGpu,false); assert.equal(rejected.rows[1].device.fallbackReason,undefined);
    assert.equal(record.trials.filter(t=>t.variant.id===variant&&t.status==='skipped').length,3);
  }
  assert.deepEqual(record.summary.map(t=>t.device),['cpu']);
});

test('a hidden trial is kept as invalid, retries after visibility, and cancellation terminates its worker', async () => {
  const page = new EventTarget(); page.hidden = false; page.visibilityState = 'visible';
  const f = fixture(); let hiddenOnce = false;
  const record = await startDeviceBenchmark({cases:benchmarkCases(base),methods:['echoSpline'],repeats:1,warmup:false,
    prepare:async()=>scene,makeMethod:f.makeMethod,makeEvaluator:evaluator,page,
    onProgress:event=>{
      if(event.snapshot === 1 && !hiddenOnce){
        hiddenOnce = true; page.hidden = true; page.visibilityState = 'hidden'; page.dispatchEvent(new Event('visibilitychange'));
        queueMicrotask(()=>{page.hidden = false; page.visibilityState = 'visible'; page.dispatchEvent(new Event('visibilitychange'));});
      }
    }}).promise;
  assert.equal(record.trials[0].status,'hidden'); assert.equal(record.trials[1].attempt,2);
  assert.equal(record.trials[1].status,'complete'); assert.equal(f.maximum,1);
  let handle;
  handle = startDeviceBenchmark({cases:benchmarkCases(base),methods:['echoSpline'],repeats:3,warmup:true,
    prepare:async()=>scene,makeMethod:f.makeMethod,makeEvaluator:evaluator,page,
    onProgress:event=>{if(event.snapshot === 1)handle.cancel();}});
  assert.equal((await handle.promise).status,'cancelled');
});


test('quadratic patch displacement bounds reproduce known translation and curvature changes', () => {
  const patch = {id:'1h',center:[0,0],phi:0,kappa:0,sg:1,ell:2,status:'supported'};
  const translation = compareWallOutputs({candidates:[{...patch,center:[3,4]}]}, {candidates:[patch]});
  assert.equal(translation.maxCandidatePatchDisplacementBoundM,5);
  assert.equal(translation.discreteOutputChanges,0);
  const bending = compareWallOutputs({candidates:[{...patch,kappa:1,status:'pending'}]}, {candidates:[patch]});
  assert.equal(bending.maxCandidatePatchDisplacementBoundM,2);
  assert.equal(bending.discreteOutputChanges,1);
  assert.equal(bending.exact,false);
  const missing = compareWallOutputs({candidates:[]},{candidates:[patch]});
  assert.equal(missing.unmatchedCandidates,1); assert.equal(missing.discreteOutputChanges,1);
});

test('display rows retain rejected warm-ups without mixing their durations into measured summaries', () => {
  const record = {summary:[{caseId:'simple-3',method:'wmp',device:'cpu',n:3,medianMs:20}],trials:[
    {caseId:'simple-3',method:'wmp',variant:{id:'gpu'},stage:'warmup',status:'complete',rejection:'Output parity tolerance exceeded',totalMs:10,rows:[{mapF1:.8}],maxCandidatePatchDisplacementBoundM:1.4,discreteOutputChanges:86},
    {caseId:'simple-3',method:'wmp',variant:{id:'gpu'},stage:'measured',status:'skipped',reason:'Output parity tolerance exceeded'},
    {caseId:'simple-3',method:'gat',variant:{id:'gpu'},stage:'warmup',status:'unavailable',error:'GPU calibration failed',rows:[]},
  ]};
  const rows = benchmarkDisplayRows(record);
  assert.equal(rows.length,3); assert.equal(record.summary.length,1);
  assert.equal(rows[1].n,0); assert.equal(rows[1].timingStage,'warm-up'); assert.equal(rows[1].diagnosticMs,10);
  assert.equal(rows[1].medianMs,undefined); assert.equal(rows[1].discreteOutputChanges,86);
  assert.equal(rows[2].diagnosticMs,null); assert.equal(rows[2].excludedReason,'GPU calibration failed');
});


test('display rows show exhausted hidden trials without reporting partial timing or accuracy', () => {
  const trials = [1,2,3].map(attempt => ({caseId:'rugged-10',method:'spline-cnn',variant:{id:'neural-gpu'},
    stage:'measured',round:0,status:'hidden',attempt,error:'Page became hidden',totalMs:12,
    rows:[{ms:12,mapF1:.8}],maxCandidatePatchDisplacementBoundM:2,discreteOutputChanges:3}));
  const record = {summary:[{caseId:'rugged-10',method:'spline-cnn',device:'cpu',n:1,medianMs:20}],trials};
  const rows = benchmarkDisplayRows(record);
  assert.equal(rows.length,2); assert.equal(record.summary.length,1);
  const hidden = rows[1];
  assert.equal(hidden.device,'neural-gpu'); assert.equal(hidden.n,0); assert.equal(hidden.timingStage,'screening');
  assert.equal(hidden.diagnosticMs,null); assert.equal(hidden.finalMapF1,null);
  for (const key of ['medianMs','minMs','maxMs','maxCandidatePatchDisplacementBoundM','discreteOutputChanges','admissible','outputExact'])
    assert.equal(hidden[key],undefined,key);
  assert.match(hidden.excludedReason,/Page hidden.*final allowed attempt.*3 attempts/);
  assert.match(hidden.excludedReason,/Keep this tab visible and retry/);
});

test('hidden diagnostics appear only after exhaustion and do not replace a completed measurement', () => {
  const hidden = attempt => ({caseId:'rugged-10',method:'spline-cnn',variant:{id:'neural-gpu'},
    stage:'measured',round:0,status:'hidden',attempt,error:'Page became hidden',rows:[]});
  assert.deepEqual(benchmarkDisplayRows({summary:[],trials:[hidden(1),hidden(2)]}),[]);
  const retryableFailure = {...hidden(1),status:'failed',error:'Estimator worker failed',retryableInitialization:true};
  const exhausted = benchmarkDisplayRows({summary:[],trials:[retryableFailure,hidden(2),hidden(3)]});
  assert.equal(exhausted.length,1); assert.equal(exhausted[0].n,0);
  assert.match(exhausted[0].excludedReason,/Page hidden.*3 attempts/);
  const completed = {...hidden(1),round:1,status:'complete',totalMs:15,rows:[{ms:15,mapF1:.9}],
    admissible:true,backendVerified:true,outputExact:true};
  const trials = [hidden(1),hidden(2),hidden(3),completed],summary=summarizeDeviceTrials(trials);
  const recovered = benchmarkDisplayRows({summary,trials});
  assert.equal(recovered.length,1); assert.equal(recovered[0].n,1); assert.equal(recovered[0].medianMs,15);
  assert.equal(recovered[0].excludedReason,undefined); assert.equal(recovered[0].admissible,true);
});


test('initialization-only worker failures retry twice at most and preserve failed attempts', async () => {
  const f = fixture(); let attempts = 0;
  const makeMethod = (method,input,domain) => {
    attempts++;
    if(attempts <= 2) return {ready:Promise.reject(new Error('Estimator worker failed')),close(){}};
    return f.makeMethod(method,input,domain);
  };
  const record = await startDeviceBenchmark({cases:benchmarkCases(base),methods:['echoSpline'],repeats:1,warmup:false,
    prepare:async()=>scene,makeMethod,makeEvaluator:evaluator,page:undefined}).promise;
  assert.equal(record.status,'complete'); assert.equal(attempts,4);
  assert.deepEqual(record.trials.slice(0,3).map(t=>[t.status,t.attempt,t.retryableInitialization]),[
    ['failed',1,true],['failed',2,true],['complete',3,false]]);
  assert.ok(record.summary.every(s=>s.admissible));
});

test('persistent CPU initialization failure stops before GPU comparisons', async () => {
  let attempts = 0;
  const record = await startDeviceBenchmark({cases:benchmarkCases(base),methods:['echoSpline'],repeats:3,warmup:true,
    prepare:async()=>scene,makeMethod:(method,input)=>{
      assert.equal(input.computeDevice,'cpu'); attempts++;
      return {ready:Promise.reject(new Error('Estimator worker failed')),close(){}};
    },makeEvaluator:evaluator,page:undefined}).promise;
  assert.equal(record.status,'failed'); assert.equal(attempts,3);
  assert.match(record.error,/CPU reference failed.*3 attempt.*stopped before GPU/);
  assert.equal(record.trials.length,3); assert.equal(record.summary.length,0);
  assert.equal(record.trials[2].retryExhausted,true);
});

test('worker failure after initialization is not retried and failed candidates cannot win', async () => {
  let attempts = 0;
  const record = await startDeviceBenchmark({cases:benchmarkCases(base),methods:['echoSpline'],repeats:3,warmup:true,
    prepare:async()=>scene,makeMethod:()=>{
      attempts++;
      return {ready:Promise.resolve({requested:'cpu'}),step:async()=>{throw new Error('Estimator worker failed');},close(){}};
    },makeEvaluator:evaluator,page:undefined}).promise;
  assert.equal(record.status,'failed'); assert.equal(attempts,1);
  assert.equal(record.trials[0].retryableInitialization,false);
  const good = {caseId:'current',method:'echoSpline',variant:{id:'gpu'},stage:'measured',status:'complete',
    totalMs:1,rows:[{ms:1,mapF1:.8}],admissible:true,backendVerified:true,outputExact:true};
  const summary = summarizeDeviceTrials([good,{...good,status:'failed',error:'Inference failed',initialized:{},rows:[]}]);
  assert.equal(summary[0].admissible,false); assert.equal(summary[0].excludedReason,'Inference failed');
});

test('progress saves omit large arrays while the final save retains measurements, all rows and representative outputs', async t => {
  const posts = [], source = {revision:'test-revision',dirtySourceHash:'fixed-source'}, f = fixture();
  t.mock.method(globalThis,'fetch',async (url,options) => {
    if(url === '/__benchmark/source') return new Response(JSON.stringify(source));
    assert.equal(url,'/__benchmark/result'); assert.equal(options.method,'POST');
    posts.push({payload:JSON.parse(options.body),bytes:Buffer.byteLength(options.body)});
    return new Response('{}');
  });
  const record = await startDeviceBenchmark({cases:benchmarkCases(base),methods:['echoSpline'],repeats:1,warmup:false,
    prepare:async()=>scene,makeMethod:f.makeMethod,makeEvaluator:evaluator,page:undefined,localSave:true}).promise;
  assert.equal(record.status,'complete'); assert.equal(record.saveError,undefined);
  const progress = posts.slice(0,-1), final = posts.at(-1);
  assert.equal(progress.length,2);
  for(const post of progress){
    assert.equal(post.payload.recordMode,'progress');
    assert.ok(post.payload.cases.every(c=>!Object.hasOwn(c,'wires')&&!Object.hasOwn(c,'evaluationTruth')));
    assert.ok(post.payload.trials.every(run=>!Object.hasOwn(run,'frames')&&!Object.hasOwn(run,'rows')));
    assert.ok(post.bytes < final.bytes);
  }
  assert.equal(final.payload.recordMode,undefined); assert.equal(record.recordMode,undefined);
  assert.equal(final.payload.status,'complete'); assert.deepEqual(final.payload.cases[0].wires,scene.wire);
  assert.deepEqual(final.payload.cases[0].evaluationTruth.truth,scene.truth);
  assert.deepEqual(final.payload.trials.map(run=>run.rows),record.trials.map(run=>run.rows));
  assert.deepEqual(final.payload.trials.map(run=>run.frames),record.trials.map(run=>run.frames));
  assert.ok(final.payload.trials.every(run=>run.rows.length===2&&run.frames.length===2));
});


test('100-prefix geometry samples preserve endpoints, first difference and both interior maximum-error frames', () => {
  const frames = Object.freeze(Array.from({length:100},(_,i)=>({t:i+1,curves:[[[i,0]]]})));
  const differences = Array.from({length:100},()=>({exact:true,maxVertexDistanceM:0,maxCandidatePatchDisplacementBoundM:0}));
  differences[17] = {...differences[17],exact:false,maxVertexDistanceM:.001};
  differences[52] = {...differences[52],exact:false,maxVertexDistanceM:.005};
  differences[71] = {...differences[71],exact:false,maxCandidatePatchDisplacementBoundM:1.6};
  const sampled = sampleBenchmarkFrames(frames,Object.freeze(differences));
  assert.deepEqual(sampled.frameIndices,[0,17,52,71,99]);
  assert.deepEqual(sampled.frames,sampled.frameIndices.map(i=>frames[i]));
  assert.equal(frames.length,100); assert.equal(differences.length,100);
  const tied = Array.from({length:100},()=>({exact:true,maxVertexDistanceM:0,maxCandidatePatchDisplacementBoundM:0}));
  tied[37] = {exact:false,maxVertexDistanceM:1,maxCandidatePatchDisplacementBoundM:2};
  assert.deepEqual(sampleBenchmarkFrames(frames,tied).frameIndices,[0,37,99]);
  assert.deepEqual(sampleBenchmarkFrames(frames).frameIndices,[0,99]);
  assert.deepEqual(sampleBenchmarkFrames([]),{frames:[],frameIndices:[]});
  assert.deepEqual(sampleBenchmarkFrames([frames[0]]).frameIndices,[0]);
});

test('retaining representative geometry does not shorten the 100-prefix timing and parity records', async () => {
  const f = fixture(), longScene = {...scene,wire:Array.from({length:100},(_,i)=>({t:i+1,configs:[]}))};
  const record = await startDeviceBenchmark({cases:benchmarkCases({...base,snapshots:100}),methods:['echoSpline'],repeats:1,warmup:false,
    prepare:async()=>longScene,makeMethod:f.makeMethod,makeEvaluator:evaluator,page:undefined}).promise;
  assert.equal(record.status,'complete'); assert.equal(record.trials.length,2);
  for(const run of record.trials){
    assert.equal(run.rows.length,100); assert.deepEqual(run.rows.map(r=>r.t),Array.from({length:100},(_,i)=>i+1));
    assert.ok(run.rows.every(row=>row.outputSha256.length===64&&row.parity.exact));
    assert.deepEqual(run.frameIndices,[0,99]); assert.equal(run.frames.length,2);
  }
  assert.equal(record.summary.find(s=>s.device==='cpu').medianMs,400);
  assert.equal(record.summary.find(s=>s.device==='gpu').medianMs,200);
});
