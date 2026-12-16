import test from 'node:test';
import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import { JSDOM } from 'jsdom';
import { experimentSettings } from '../../drf/experiment-settings.mjs';
import { EchoComparison, echoProtocol } from '../../drf/echo-comparison.mjs';
import { createSceneGeometry,generateSnapshot } from '../../drf/scenario.mjs';
import { useHistoricalReferenceGrid } from './fixtures/reference-fit-grid.mjs';
import { gpSubset } from '../../drf/gat-gpr.mjs';
import { isSplineSlam, slamVariantName, rightMethods, recordedMethodName, activeRightMethods, canonicalRightMethod } from '../../drf/right-methods.mjs';
import { fitMethodLabel, setMethodLabel } from '../../drf/method-label.mjs';

test('saved SLAM results distinguish their recorded position sensors',()=>{
  assert.equal(recordedMethodName({id:'spline-slam-range',slamVariant:'geometry',name:'SLAM (Geometry only · 2 APs)'}),'SLAM (Geometry only + 2 APs)');
  assert.equal(recordedMethodName({id:'drive-slam',slamVariant:'drive',name:'Drive SLAM'}),'SLAM (Drive)');
  assert.equal(recordedMethodName({id:'drive-slam-survey',slamVariant:'drive-survey',name:'Drive SLAM + survey'}),'SLAM (Drive + survey)');
  const name=parameters=>recordedMethodName({id:'spline-slam',parameters});
  assert.match(name({knownStartVehicles:'all',poseInputs:'starts-and-echoes'}),/No Direct Ranges/);
  assert.match(name({knownStartVehicles:'all'}),/Recorded Odometry/);
  assert.match(name({knownStartVehicle:1}),/Recorded V1 \+ Odometry/);
  assert.match(recordedMethodName({id:'spline-slam-range'}),/Recorded V1 \+ Odometry \+ Direct Ranges/);
  assert.equal(recordedMethodName({id:'spline-slam-range',parameters:{poseInputs:'anchor-echoes-and-direct-ranges'}}),rightMethods['spline-slam-range'].name);
});

for(const [full,short] of [['SLAM (Geometry only + 2 APs)','SLAM (2 APs)'],['EchoSpline-GBDT','ES-GBDT'],
  ['EchoSpline-CNN (Rugged Wall Recovery)','EchoSpline-CNN'],['EchoSpline-Adaptive (5 of 10 vehicles)','EchoSpline-Adaptive']])
test(`a wrapped ${full} label keeps its accessible name and expands again when it fits`,()=>{
  const doc=new JSDOM('<table><tr><th></th></tr></table>').window.document;
  const heading=doc.querySelector('th');
  let lines=[{width:60},{width:40}];
  heading.getClientRects=()=>[{width:60}];
  doc.defaultView.Range.prototype.getClientRects=()=>lines;
  setMethodLabel(heading,full);
  assert.equal(heading.textContent,short);
  assert.equal(heading.getAttribute('aria-label'),full);
  lines=[{width:120}];
  fitMethodLabel(heading);
  assert.equal(heading.textContent,full);
  setMethodLabel(heading,'WM-P');
  assert.equal(heading.textContent,'WM-P');
  assert.equal(heading.hasAttribute('aria-label'),false);
});

test('the map heading owns the ordered selector; its form still saves/defaults the experiment',()=>{
  const dom=new JSDOM(readFileSync(new URL('../../drf.html',import.meta.url),'utf8'));
  const doc=dom.window.document,select=doc.querySelector('#rightMethod');
  assert.equal(select.closest('#baselinePane h3')?.contains(select),true);
  assert.equal(doc.querySelector('#experimentSidebar').contains(select),false);
  assert.equal(select.form,doc.querySelector('#settings'));
  assert.equal(doc.querySelector('[name="slamVariant"],#slamVariantField'),null);
  assert.equal(select.getAttribute('aria-label'),'Right-hand method');
  const left=doc.getElementById('leftMethod');
  assert.equal(left.getAttribute('aria-label'),'Left-hand method');
  assert.equal(left.form,select.form);
  assert.equal(left.value,'echoSpline');
  const help=doc.getElementById(select.getAttribute('aria-describedby'));
  assert.match(help.textContent,/does not learn vehicle trajectories/);
  assert.match(help.textContent,/trained on vehicle movement patterns/);
  assert.doesNotMatch(doc.body.textContent,/no training|No Direct|1 reading each/i);
  assert.equal(select.querySelector('[value="spline-slam"]'),null);
  assert.equal(select.querySelector('[value="spline-slam-range"]').text,'SLAM (Geometry only + 2 APs)');
  assert.deepEqual(Object.keys(rightMethods),['gat','gat-range-fit','wmp','spline-cnn','spline-cnn-fast','pair-ridge','pair-gbdt','vehicle-adaptive','pair-extra-trees','spline-slam','spline-slam-range','drive-slam','drive-slam-survey','arc']);
  assert.deepEqual(Array.from(select.options).filter(o=>!o.hidden).map(o=>o.value),['echoSpline','gat','gat-range-fit','wmp','spline-cnn-fast','vehicle-adaptive','pair-extra-trees','spline-slam-range','drive-slam','drive-slam-survey','spline-slam-range:motion']);
  assert.deepEqual(activeRightMethods,Object.keys(rightMethods).filter(id=>!['spline-cnn','pair-ridge','pair-gbdt','spline-slam'].includes(id)));
  assert.equal(rightMethods['vehicle-adaptive'].name,'EchoSpline-Adaptive (5 of 10 vehicles)');
  for(const id of ['pair-ridge','pair-gbdt']){
    assert.equal(select.querySelector(`[value="${id}"]`),null);
    assert.equal(rightMethods[id].deprecated,true);
    assert.equal(recordedMethodName({id}),rightMethods[id].name);
  }
  assert.equal(rightMethods['spline-cnn'].name,'이전 EchoSpline-CNN');
  assert.equal(rightMethods['spline-cnn'].deprecated,true);
  assert.equal(experimentSettings({rightMethod:'wmf'}).rightMethod,undefined);
  for(const option of select.options){
    const [method,variant]=option.value.split(':');
    assert.equal(option.text,method==='echoSpline'?'EchoSpline':isSplineSlam(method)?slamVariantName(method,variant,'2 APs'):method==='spline-cnn-fast'?'EchoSpline-CNN (Rugged Wall Recovery)':rightMethods[method].name);
  }
  assert.equal(select.value,'wmp');assert.equal(doc.querySelector('#showInterpolation').checked,true);
  assert.equal(select.querySelector('option[value="gbdt"]'),null);
  select.value='vehicle-adaptive';assert.equal(new dom.window.FormData(select.form).get('rightMethod'),'vehicle-adaptive');
  select.value='arc';assert.equal(new dom.window.FormData(select.form).get('rightMethod'),'arc');
  select.value='spline-cnn-fast';assert.equal(new dom.window.FormData(select.form).get('rightMethod'),'spline-cnn-fast');
  assert.equal(rightMethods['spline-cnn-fast'].name,'EchoSpline-CNN');
  const saved=experimentSettings({rightMethod:'spline-cnn-fast'});
  assert.equal(experimentSettings(JSON.parse(JSON.stringify(saved))).rightMethod,'spline-cnn-fast');
  assert.equal(experimentSettings({rightMethod:'spline-cnn'}).rightMethod,'spline-cnn-fast');
  assert.equal(canonicalRightMethod('spline-cnn'),'spline-cnn-fast');
  assert.equal(canonicalRightMethod('wmf'),'wmp');
  assert.equal(canonicalRightMethod('gbdt'),'wmp');
  assert.equal(experimentSettings({rightMethod:'gbdt'}).rightMethod,undefined);
  assert.deepEqual(echoProtocol({rightMethod:'gbdt'}),echoProtocol({rightMethod:'wmp'}));
  assert.equal(experimentSettings({rightMethod:'arc'}).rightMethod,'arc');
  assert.equal(experimentSettings({}).rightMethod,undefined);
  assert.throws(()=>experimentSettings({rightMethod:'invalid'}));
});

test('frozen learned methods reproduce independent Python estimates on the reference grid',async()=>{
  const input=experimentSettings({scene:'paper-upper',vehicles:3,snapshots:16,seed:3296639392,sigmaDGeometry:3});
  const g=createSceneGeometry(input),ws=Array.from({length:16},(_,i)=>generateSnapshot(input,g.spans,i+1,g.wallModel).wire);
  // Original PyTorch/SciPy outputs. Tolerances cover float32 network arithmetic.
  const references={gat:[1200,600,29.14453771,24.46586186,.001],arc:[16,8,7,35.52304860,.001]};
  let left;
  for(const [id,[length,index,x,y,tolerance]] of Object.entries(references)){
    const model=new EchoComparison({...input,rightMethod:id,splineInitializer:'range-rate'},g.domain);
    await model.loadModel();
    for(const wire of ws){model.spline.observe(wire);model.model?.observe(wire);}
    useHistoricalReferenceGrid(model.spline,[0,100]);
    if(id==='gat')model.model.limits=[0,100];
    const fit=model.spline.estimate();
    const output=model.model.estimate();
    assert.equal(output.curves[0].length,length);
    const point=output.curves[0][index];
    assert.ok(Math.abs(point[0]-x)<tolerance && Math.abs(point[1]-y)<tolerance,id);
    if(left)assert.deepEqual(fit.curves,left);else left=fit.curves;
    model.close();
  }
  assert.deepEqual(gpSubset(1502).slice(0,5),[317,1404,1425,954,1257]);
});


test('current CNN shares the updated spatial anchor and restores historical anchors by version',()=>{
  for(const rightMethod of ['spline-cnn','spline-cnn-fast']){
    const input={scene:'paper-upper',vehicles:3,rightMethod},domain=[0,100,-20,50];
    const shared=new EchoComparison(input,domain),custom=new EchoComparison({...input,echoKnotM:4},domain);
    assert.equal(shared.id,'spline-cnn-fast');assert.equal(custom.id,'spline-cnn-fast');
    assert.equal(shared.cnnConfigs,undefined);assert.equal(custom.cnnConfigs,undefined);
    assert.equal(shared.protocol.guarded.id,'spline-cnn-fast');
    assert.equal(shared.fixedSpline,shared.spline);
    assert.equal(shared.fixedSpline.initializer,'spatial-tangent-20261204');
    const oldSpatial=new EchoComparison({...input,splineInitializer:'spatial-tangent'},domain);
    assert.notEqual(oldSpatial.fixedSpline,oldSpatial.spline);
    assert.equal(oldSpatial.fixedSpline.initializer,'common-tangent');
    assert.equal(oldSpatial.spline.grid.initialBending,.4);oldSpatial.close();
    const archived=new EchoComparison({...input,splineInitializer:'common-tangent'},domain);
    assert.equal(archived.fixedSpline,archived.spline);archived.close();
    assert.notEqual(custom.fixedSpline,custom.spline);
    assert.equal(echoProtocol(input).guarded.id,rightMethod);
    shared.close();custom.close();
  }
  assert.notEqual(echoProtocol({rightMethod:'spline-cnn-fast'}).guarded.revision,echoProtocol({rightMethod:'spline-cnn'}).guarded.revision);
  assert.equal(echoProtocol({rightMethod:'spline-cnn'}).guarded.name,'이전 EchoSpline-CNN');
  const defaults=new EchoComparison({vehicles:3},[0,100,-20,50]);
  assert.equal(defaults.id,'wmp');defaults.close();
});


test('family defaults and explicit historical overrides are preserved in the recorded protocol',()=>{
  const family=(rightMethod,extra={})=>echoProtocol(experimentSettings({rightMethod,...extra})).guarded;
  const rugged=family('spline-cnn-fast'),fast=family('pair-extra-trees'),slam=family('spline-slam');
  assert.deepEqual([rugged.mapUpdateStride,rugged.residualWeight],[4,1]);
  assert.deepEqual([fast.warmupFrames,fast.mapUpdateStride],[15,3]);
  for(const splineInitializer of ['common-tangent','spatial-tangent','range-rate']){
    assert.equal(family('spline-cnn-fast',{splineInitializer}).residualWeight,.5);
    assert.equal(family('pair-extra-trees',{splineInitializer}).mapUpdateStride,4);
  }
  assert.deepEqual([slam.mapUpdateStride,slam.parameters.poseSteps],[8,2]);
  assert.equal(family('spline-slam-range').parameters.poseSteps,2);
  for(const id of ['spline-slam','spline-slam-range']){
    const input=experimentSettings({rightMethod:id,vehicles:3});
    const run=new EchoComparison(input,undefined,'guarded');
    assert.equal(experimentSettings(JSON.parse(JSON.stringify(input))).rightMethod,id);
    assert.equal(run.id,id);assert.equal(run.protocol.guarded.id,id);
    assert.equal(input.trajectory,'slam-curved');assert.equal(run.protocol.guarded.parameters.trajectory,undefined);
    assert.equal(run.protocol.guarded.parameters.knownStartVehicles,id==='spline-slam'?'all':'reference-only');
    assert.equal(run.protocol.guarded.parameters.knownStartVehicle,id==='spline-slam'?undefined:1);
    assert.equal(run.protocol.guarded.parameters.useDirectRanges,id==='spline-slam-range');
    assert.equal(run.slam.useDirectRanges,id==='spline-slam-range');
    assert.equal(run.protocol.guarded.parameters.useOdometry,false);
    assert.equal(run.protocol.guarded.parameters.modelRevision,id==='spline-slam-range'?'survey-remap-20261204':'cooperative-echo-gaps-20261207');
    assert.equal(Boolean(run.slam.reportRefinement),id==='spline-slam');
    assert.equal(run.protocol.guarded.parameters.mapHead,run.slam.mapHead);
    assert.equal(run.protocol.guarded.parameters.bundlePose,!!run.slam.bundle);
    assert.equal(run.protocol.guarded.parameters.supplementalProfile,id==='spline-slam-range');
    assert.equal(run.protocol.guarded.parameters.profileStride,id==='spline-slam-range'?3:undefined);
    const unrefined=family(id,{slamPoseSteps:0,splineInitializer:'spatial-tangent',echoSupportM:5.5});
    assert.equal(unrefined.parameters.bundlePose,false);
    assert.equal(unrefined.parameters.supportDistanceM,5.5);
    assert.equal(run.protocol.guarded.parameters.poseInputs,id==='spline-slam-range'?'anchor-echoes-and-direct-ranges':'starts-and-echoes');
    run.close();
  }
  assert.deepEqual(family('spline-slam',{sigmaP:0}),family('spline-slam',{sigmaP:.8}));
  for(const id of ['pair-ridge','pair-gbdt'])assert.equal(family(id).mapUpdateStride,1);
  const input=experimentSettings({rightMethod:'pair-extra-trees',splineInitializer:'range-rate',pairMapStride:1,pairWarmupFrames:0});
  assert.deepEqual(experimentSettings(JSON.parse(JSON.stringify(input))),input);
  assert.equal(echoProtocol(input).echoSpline.parameters.initializer,'range-rate');
  assert.equal(echoProtocol(input).guarded.mapUpdateStride,1);
});
