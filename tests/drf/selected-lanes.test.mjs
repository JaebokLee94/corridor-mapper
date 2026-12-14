import test from 'node:test';
import assert from 'node:assert/strict';
import {Worker} from 'node:worker_threads';
import {simulatorPageSettings} from '../../drf/experiment-settings.mjs';
import {createRunEngine} from '../../drf/run-engine.mjs';
import {workerMethod} from '../../drf/method-client.mjs';
import {runExperiment} from '../../drf/sweep.mjs';

const base={scene:'layered',wallSide:'upper',route:'free',speedProfile:'variable',
  vehicles:10,snapshots:12,seed:731865,grid:100,sigmaP:0,sigmaD:.4,resolution:.6,
  specular:true,roughness:0,lambda0:0,computeDevice:'cpu',splineInitializer:'spatial-tangent-20261204'};
const settings=(leftMethod,rightMethod,extra)=>simulatorPageSettings({...base,leftMethod,rightMethod,...extra});

async function run(input,createMethod){
  const events=[];
  const engine=createRunEngine({emit:event=>events.push(event),createMethod});
  await engine.command({type:'start',requestId:1,input});
  assert.equal(events.at(-1).mode,'done',events.at(-1).message);
  const frames=events.filter(e=>e.type==='frame');
  assert.equal(frames.length,input.snapshots);
  return {frames,...events.find(e=>e.type==='prepared')};
}

test('a reversed comparison gives the same maps and scores at every prefix in real workers',async()=>{
  const normal=await run(settings('echoSpline','pair-ridge'));
  const input=settings('pair-ridge','echoSpline');
  const swapped=await run(input,(side,cfg,domain)=>workerMethod(new Worker(
    new URL('../../tools/simulation-worker.mjs',import.meta.url),{workerData:{mode:'estimator'}}),side,cfg,domain));
  assert.deepEqual(swapped.scenario.wire,normal.scenario.wire);
  assert.equal(swapped.protocol.echoSpline.id,'pair-ridge');
  assert.equal(swapped.protocol.echoSpline.tuning.id,input.pairFitRevision);
  assert.equal(swapped.protocol.guarded.name,'EchoSpline');
  for(const [left,right] of [['echoSpline','guarded'],['guarded','echoSpline']]){
    assert(swapped.frames.at(-1).frame.methods[left].curves.length);
    for(const [k,row] of swapped.frames.entries()){
      const other=normal.frames[k];
      assert.deepEqual(row.frame.methods[left].curves,other.frame.methods[right].curves);
      assert.deepEqual(row.evaluation.methods[left].interpolation,other.evaluation.methods[right].interpolation);
      assert.equal(row.evaluation.methods[left].method,other.evaluation.methods[right].method);
    }
  }
  assert.equal(swapped.frames.at(-1).frame.methods.echoSpline.availablePairCount,45);
});

test('the same selector in both slots owns independent prefix state',async()=>{
  const input=settings('pair-gbdt','pair-gbdt',{vehicles:3,snapshots:6});
  const {frames}=await run(input);
  const {echoSpline,guarded}=frames.at(-1).frame.methods;
  assert.notEqual(echoSpline,guarded);
  assert.ok(echoSpline.curves.length);
  assert.deepEqual(echoSpline.curves,guarded.curves);
});

test('each selected pair method initializes with its own production parameters and no scene truth',async()=>{
  for(const id of ['pair-ridge','pair-gbdt','pair-extra-trees']){
    const cfg=settings(id,'gat');
    let packet;
    const fake={postMessage(message){packet=message;this.onmessage({data:{type:'initialized'}});},terminate(){}};
    const left=workerMethod(fake,'echoSpline',cfg,[0,100,-40,50]);
    await left.ready;left.close();
    assert.equal(packet.side,'guarded');
    assert.equal(packet.rightMethod,id);
    assert.ok(packet.pairFitRevision);
    for(const k of ['seed','truth','trajectory','speedProfile','wallModel','sigmaM','deltaM','leftMethod','echoFitRevision'])
      assert(!Object.hasOwn(packet,k),k);
    const right=workerMethod(fake,'guarded',cfg,[0,100,-40,50]);
    await right.ready;right.close();
    assert.equal(packet.rightMethod,'gat');
    assert(!Object.hasOwn(packet,'pairFitRevision'));
  }
});

test('left No Direct and right Direct workers receive only their own survey and ranges',async()=>{
  const cfg=settings('spline-slam','spline-slam-range',{vehicles:3,snapshots:2,
    leftSlamVariant:'geometry',slamVariant:'geometry'});
  const wires={};
  const result=await run(cfg,(side,input)=>{
    assert.equal(side,'guarded');
    const received=wires[input.rightMethod]=[];
    return {step(wire){received.push(wire);return {candidates:[],curves:[],ms:0};},close(){}};
  });
  const echo=wires['spline-slam'],direct=wires['spline-slam-range'];
  assert.deepEqual(echo[0].slamKnownStarts,result.scenario.truth[0].p);
  assert.deepEqual(direct[0].slamAnchorStart,echo[0].slamKnownStarts[0]);
  for(const [i,w] of echo.entries()){
    assert.deepEqual(w.configs,direct[i].configs);
    assert.deepEqual(Object.keys(w.configs[0]).sort(),['i','j','paths']);
    assert(!('slamDirectRanges' in w || 'slamAnchorStart' in w || 'slamKnownStarts' in direct[i]));
    assert.equal(direct[i].slamDirectRanges.length,3);
  }
  assert(!('slamKnownStarts' in echo[1] || 'slamAnchorStart' in direct[1]));
});

test('sweep retains left WM-P patch and interpolation scores alongside a fitted curve',async()=>{
  const input=settings('wmp','pair-extra-trees',{vehicles:3,snapshots:6});
  const live=await run(input),sweep=await runExperiment(input);
  const last=live.frames.at(-1).evaluation.methods;
  assert.equal(sweep.input.leftMethod,'wmp');
  for(const side of ['echoSpline','guarded'])
    assert.equal(sweep.methods[side].summary.rawMapF1,last[side].interpolation.rawMap.mapF1);
  assert.equal(sweep.methods.echoSpline.summary.checkedCentreMapF1,last.echoSpline.interpolation.checked.mapF1);
  assert.equal(sweep.protocol.guarded.id,'pair-extra-trees');
});

test('Adaptive sends only ten requested links to its worker and agrees across panes and sweep',async()=>{
  const full=settings('vehicle-adaptive','pair-extra-trees',{sigmaP:.2});
  const seen=[];
  const live=await run(full,(side,cfg,domain)=>{
    const client=workerMethod(new Worker(new URL('../../tools/simulation-worker.mjs',import.meta.url),
      {workerData:{mode:'estimator'}}),side,cfg,domain);
    return {...client,step(wire,limit){
      if(side==='echoSpline'){
        assert.equal(wire.configs.length,10);
        assert.equal(new Set(wire.configs.map(c=>c.i+':'+c.j)).size,10);
        seen.push([...new Set(wire.configs.flatMap(c=>[c.i,c.j]))].sort((a,b)=>a-b));
      }else assert.equal(wire.configs.length,45);
      return client.step(wire,limit);
    }};
  });
  assert.equal(live.protocol.echoSpline.parameters.selectionStage,'before ranging');
  assert.equal(live.protocol.guarded.id,'pair-extra-trees');
  const reverse=settings('pair-extra-trees','vehicle-adaptive',{sigmaP:.2});
  const swapped=await run(reverse);
  assert.equal(seen.length,full.snapshots);
  for(const [k,{frame}] of live.frames.entries()){
    const left=frame.methods.echoSpline,right=swapped.frames[k].frame.methods.guarded;
    assert.equal(seen[k].length,5);
    assert.deepEqual(left.selectedVehicles,seen[k]);
    assert.deepEqual(right.selectedVehicles,seen[k]);
    assert.equal(left.selectedPairCount,10);
    assert.equal(left.availablePairCount,45);
    assert.ok(left.selectionMs>=0 && left.selectionMs<=left.ms);
    assert.deepEqual(left.curves,right.curves);
    assert.deepEqual(frame.methods.guarded.curves,swapped.frames[k].frame.methods.echoSpline.curves);
  }
  const last=live.frames.at(-1);
  assert.ok(last.frame.methods.echoSpline.curves.length);
  const sweep=await runExperiment(full);
  assert.equal(sweep.methods.echoSpline.summary.rawMapF1,last.evaluation.methods.echoSpline.interpolation.rawMap.mapF1);
  // The single-method device benchmark starts at the worker client directly.
  const packets=[];
  const worker={postMessage(message){
    packets.push(message);
    this.onmessage({data:message.type==='init'?{type:'initialized'}:{methods:{ms:1}}});
  },terminate(){}};
  const bench=workerMethod(worker,'guarded',reverse,live.scenario.domain);
  await bench.ready;
  const row=await bench.step(live.scenario.wire[0]);
  bench.close();
  assert.equal(packets[0].side,'echoSpline');
  assert.equal(packets[1].snapshot.configs.length,10);
  assert.deepEqual(row.selectedVehicles,seen[0]);
  assert.equal(row.ms,1+row.selectionMs);
  const {estimateFinalMaps}=await import('../../drf/echo-comparison.mjs');
  const result=await estimateFinalMaps(reverse,live.scenario.domain,live.scenario.wire);
  assert.deepEqual(result.guarded.selectedVehicles,seen.at(-1));
  assert.deepEqual(result.guarded.curves,last.frame.methods.echoSpline.curves);
});
