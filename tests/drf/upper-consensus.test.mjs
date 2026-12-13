import test from 'node:test';
import assert from 'node:assert/strict';
import {simulatorPageSettings,experimentSettings} from '../../drf/experiment-settings.mjs';
import {EchoComparison,estimateFinalMaps,echoProtocol} from '../../drf/echo-comparison.mjs';
import {workerMethod} from '../../drf/method-client.mjs';
import {createSceneGeometry,generateSnapshot} from '../../drf/scenario.mjs';
import {echoFitRevision,spatialInitializer} from '../../drf/echospline-spatial.mjs';

const settings=(extra={})=>simulatorPageSettings({scene:'layered',wallSide:'upper',route:'free',
  vehicles:3,seed:1,snapshots:100,rightMethod:'gat',sigmaP:0,sigmaD:.4,resolution:.6,
  roughness:0,lambda0:0,specular:true,computeDevice:'cpu',splineInitializer:spatialInitializer,...extra});

test('upper-wall fit keeps the same right-hand GAT and preserves archived comparisons',()=>{
  for(const vehicles of [3,10])for(const speedProfile of ['native','variable']){
    const cfg=settings({vehicles,speedProfile}),p=echoProtocol(cfg);
    assert.equal(p.echoSpline.revision,echoFitRevision);
    assert.equal(p.echoSpline.wallHypothesis,'upper');
    assert.equal(p.echoSpline.parameters.radiusFrames,8);
    assert.equal(p.guarded.revision,'wide-fit-20261213');
    assert.deepEqual(experimentSettings(cfg),cfg);
    const archived=experimentSettings({...cfg,echoFitRevision:undefined});
    assert.notEqual(echoProtocol(archived).echoSpline.revision,echoFitRevision);
    assert.deepEqual(echoProtocol(archived).guarded,p.guarded);
    const custom=echoProtocol(settings({vehicles,speedProfile,echoKnotM:4,echoSupportM:5}));
    assert.equal(custom.echoSpline.parameters.knotSpacingM,4);
    assert.equal(custom.echoSpline.parameters.supportDistanceM,5);
    assert.deepEqual(custom.guarded,p.guarded);
    assert.deepEqual(echoProtocol(settings({vehicles,speedProfile,splineInitializer:'range-rate'})).guarded,p.guarded);
    for(const rightMethod of ['wmp','pair-gbdt','spline-cnn-fast','spline-slam']){
      const other=settings({vehicles,speedProfile,rightMethod});
      const c=new EchoComparison(other,[0,100,-40,50]);
      assert.deepEqual(c.protocol.echoSpline,p.echoSpline);
      if(rightMethod==='pair-gbdt'){
        assert.equal(c.pairEstimator.spline.consensusRadius,vehicles===3?5:8);
        assert.notEqual(c.pairEstimator.spline,c.spline);
      }
      assert(!c.fixedSpline?.consensusRadius);
      c.close();
    }
  }
  for(const extra of [{route:'straight'},{route:'random'},{vehicles:5},{sigmaP:.2},{sigmaD:.7},
      {specular:false},{roughness:5,lambda0:8},{resolution:0},{splineInitializer:'range-rate'}])
    assert.equal(settings(extra).echoFitRevision,undefined);
});

test('image-source ranges on a horizontal wall recover its surveyed height',()=>{
  const c=new EchoComparison(settings(),undefined,'echoSpline');
  // A reflection from y=12 is the straight path to the image of the receiver.
  for(let i=0;i<60;i++)c.spline.observe({t:i+1,configs:[{i:1,j:2,pHat_i:[i,0],pHat_j:[i+2,0],
    paths:[{dHat:Math.hypot(24,2),sigmaD:.4}]}]});
  const y=c.spline.estimate().curves.flat().map(p=>p[1]);
  assert(y.length>200 && y.every(h=>Math.abs(h-12)<.001));
  c.close();
});

test('measured-only worker matches each fresh prefix and is invariant to echo order',async()=>{
  const cfg=settings({seed:17113002,snapshots:35});
  const geo=createSceneGeometry(cfg),wires=Array.from({length:cfg.snapshots},(_,i)=>
    generateSnapshot(cfg,geo.spans,i+1,geo.wallModel).wire);
  let init;
  const worker={postMessage(msg){init=msg;this.onmessage({data:{type:'initialized'}});},terminate(){}};
  const client=workerMethod(worker,'echoSpline',cfg,geo.domain);
  await client.ready;client.close();
  assert.equal(init.echoFitRevision,echoFitRevision);
  for(const field of ['seed','truth','speedProfile','wallModel','trajectory'])assert(!(field in init));
  const c=new EchoComparison({...init,sigmaD:init.sigmaR},geo.domain,'echoSpline');
  assert.deepEqual(c.protocol.echoSpline,echoProtocol(cfg).echoSpline);
  const reversed=structuredClone(wires);
  for(const w of reversed)for(const link of w.configs)link.paths.reverse();
  assert.notDeepEqual(reversed,wires);
  for(const w of reversed){
    const map=c.stepLeft(w);
    if([1,10,23,30,cfg.snapshots].includes(w.t)){
      const prefix=await estimateFinalMaps(cfg,geo.domain,wires.slice(0,w.t));
      assert.deepEqual(map.curves,prefix.echoSpline.curves);
      if(w.t===cfg.snapshots)assert(map.curves.length);
    }
  }
  c.close();
});
