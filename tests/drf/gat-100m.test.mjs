import test from 'node:test';
import assert from 'node:assert/strict';
import {SidedGat100} from '../../drf/gat-100m.mjs';
import {neuralRuntime} from '../../drf/model-runtime.mjs';

function packet(t) {
  return {t,configs:[{i:1,j:2,pHat_i:[1,1],pHat_j:[3,3],paths:[{dHat:10}]}]};
}
async function setup(variant) {
  const runtime=await neuralRuntime('gat'),model=new SidedGat100(runtime,2,{rangeFit:false,variant});
  let tagged;
  for(let t=1;t<=4;t++)tagged=model.graphsFor(packet(t));
  return {runtime,model,...tagged};
}
test('lower-wall reflection maps the reference fleet height back into world coordinates',async()=>{
  const {runtime,model,graphs,owners}=await setup('mirror-lower');
  const row=graphs[0][0],y=idx=>row[idx]*runtime.data.sd[1]+runtime.data.mu[1];
  assert(Math.abs(y(1)-1)<1e-12);assert(Math.abs(y(3)+1)<1e-12);
  const normalizedUpper=new Float32Array([2,8,2,8,2,8,2,8]);
  model.acceptPrediction(normalizedUpper,owners,graphs);
  assert.deepEqual(model.children[0].pairs.get('1,2').points,[[2,-6]]);
});
test('two-sided soft assignments keep independent GP contact histories',async()=>{
  const {model,graphs,owners}=await setup('gated-soft');
  const pred=new Float32Array([1,-7,1,-7,1,-7,1,-7,3,8,3,8,3,8,3,8,0]);
  model.acceptPrediction(pred,owners,graphs);
  assert.deepEqual(model.children.map(c=>c.pairs.get('1,2').points),[[[1,-7]],[[3,8]]]);
  pred[16]=10;model.acceptPrediction(pred,owners,graphs);
  assert.deepEqual(model.children.map(c=>c.pairs.get('1,2').points.length),[1,2]);
});
test('loading a last-layer override preserves the independently loaded public weights',async()=>{
  const data=[[8],Buffer.from(new Float32Array(8).buffer).toString('base64')];
  const a=await neuralRuntime('gat',{'mlp.4.bias':data}),b=await neuralRuntime('gat');
  assert(a.weights['mlp.4.bias'].values.every(v=>v===0));
  assert(b.weights['mlp.4.bias'].values.some(v=>v!==0));
});
test('padded two-wall batches ignore three WebGPU alignment channels',async()=>{
  const {model,graphs,owners}=await setup('gated-soft');
  const a=[1,-7,1,-7,1,-7,1,-7,3,8,3,8,3,8,3,8,10,99,98,97];
  const b=[2,-6,2,-6,2,-6,2,-6,4,9,4,9,4,9,4,9,-10,96,95,94];
  model.acceptPrediction(Float32Array.from([...a,...b]),[owners[0],owners[0]],[graphs[0],graphs[0]]);
  assert.deepEqual(model.children.map(c=>c.pairs.get('1,2').points),[[[2,-6]],[[3,8]]]);
});

test('only opt-in simulator inputs route the GAT to the declared wall head',async t=>{
  const {experimentSettings,simulatorSettings}=await import('../../drf/experiment-settings.mjs');
  const {wall100Revision}=await import('../../drf/map-calibration.mjs');
  const {EchoComparison}=await import('../../drf/echo-comparison.mjs');
  const {default:table}=await import('../../drf/models/wall100-calibration.mjs');
  const saved=table.selection.gat;
  // Use a mirror head with no downloadable weights to exercise the public route
  // separately from whichever checkpoint a development dataset ultimately selects.
  table.selection.gat={common:'raw',lower:'special-gat-mirror',upper:'raw'};
  t.after(()=>{if(saved)table.selection.gat=saved;else delete table.selection.gat;});
  const args={scene:'layered',wallSide:'lower',vehicles:3,rightMethod:'gat',snapshots:4};
  const build=async input=>{
    const engine=new EchoComparison(input,[0,100],'guarded');t.after(()=>engine.close());
    await engine.loadModel();return engine;
  };
  const on=await build(simulatorSettings(args));
  assert.equal(on.rightPolicy.env,'lower');
  assert.equal(on.model.variant,'mirror-lower');
  for(const input of [experimentSettings(args),simulatorSettings({...args,vehicles:5}),
    simulatorSettings({...args,wallSide:'upper'}),simulatorSettings({...args,splineInitializer:'range-rate'}),
    experimentSettings({...args,mapCalibration:'unknown-revision'})]){
    const baseline=await build(input);
    assert.equal(baseline.rightPolicy,null);
    assert.equal(baseline.model.variant,undefined);
  }
  assert.equal(simulatorSettings(args).mapCalibration,wall100Revision);
  for(let frame=1;frame<=4;frame++){
    const payload=packet(frame);
    const c=payload.configs[0],path=c.paths[0];
    for(const [object,names] of [[payload,['truth','walls','seed','headingRad','slamKnownStarts']],
      [c,['specular','diffuse','contacts','wallLabels']],[path,['rho','z','contact','side']]]){
      for(const name of names)Object.defineProperty(object,name,{get(){throw Error('unavailable oracle '+name);}});
    }
    on.model.observe(payload);
  }
  assert.equal(on.model.maxGraphRows,12);
});
test('Range Fit retains its physical inverse with either a contact head or a map correction',async t=>{
  const {simulatorSettings}=await import('../../drf/experiment-settings.mjs');
  const {EchoComparison}=await import('../../drf/echo-comparison.mjs');
  const {default:table}=await import('../../drf/models/wall100-calibration.mjs');
  const id='gat-range-fit',savedSelection=table.selection[id],savedWeights=table.weights[id];
  t.after(()=>{
    if(savedSelection)table.selection[id]=savedSelection;else delete table.selection[id];
    if(savedWeights)table.weights[id]=savedWeights;else delete table.weights[id];
  });
  table.selection[id]={common:'raw',lower:'special-gat-mirror',upper:'pooled0.5'};
  table.weights[id]={pooled:Array(12).fill(0)};
  for(const side of ['lower','upper']){
    // Exercise the two base GAT paths using the controlled table above.
    const {routeRevision,...input}=simulatorSettings({scene:'layered',wallSide:side,vehicles:3,rightMethod:id,snapshots:4});
    const engine=new EchoComparison(input,[0,100],'guarded');t.after(()=>engine.close());
    await engine.loadModel();assert.equal(engine.model.rangeFit,true);
    if(side==='lower'){
      assert.equal(engine.model.variant,'mirror-lower');assert.equal(engine.rightCorrection,null);
      assert(engine.model.children.every(child=>child.rangeFit));
    }else{
      assert.equal(engine.model.variant,undefined);assert(engine.rightCorrection);
    }
  }
});
