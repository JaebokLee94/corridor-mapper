import test from 'node:test';
import assert from 'node:assert/strict';
import {experimentSettings, simulatorPageSettings, pairFitRevision} from '../../drf/experiment-settings.mjs';
import {EchoComparison, echoProtocol, estimateFinalMaps} from '../../drf/echo-comparison.mjs';
import {createSceneGeometry,generateSnapshot} from '../../drf/scenario.mjs';

const settings=(rightMethod,vehicles)=>simulatorPageSettings({scene:'layered',wallSide:'upper',
  route:'free',vehicles,snapshots:40,seed:71942,speedProfile:'variable',sigmaP:0,sigmaD:.4,
  resolution:.6,roughness:0,lambda0:0,specular:true,computeDevice:'cpu',
  splineInitializer:'spatial-tangent-20261204',rightMethod});

for(const [id,n] of [['pair-ridge',10],['pair-gbdt',3],['pair-extra-trees',10]]){
  test(id+' keeps pair selection and cached maps identical to fresh window fits',async()=>{
    const input=settings(id,n),geo=createSceneGeometry(input);
    assert.equal(input.pairFitRevision,pairFitRevision);
    const archived=experimentSettings({...input,pairFitRevision:undefined});
    assert.equal(archived.pairFitRevision,undefined);
    assert.equal(echoProtocol(archived).guarded.parameters.radiusFrames,undefined);
    const params=echoProtocol(input).guarded.parameters;
    assert.equal(params.radiusFrames,n===3?5:8);
    assert.equal(params.supportDistanceM,n===3?3:1);
    const build=cfg=>new EchoComparison(cfg,geo.domain,'guarded');
    const cached=build(input),fresh=build(input),prior=build(archived);
    const wires=[];
    try{
      for(const c of [cached,fresh,prior])await c.loadModel();
      const spline=cached.pairEstimator.spline;
      delete fresh.pairEstimator.spline.contactCache;
      let last;
      for(let t=1;t<=input.snapshots;t++){
        const w=generateSnapshot(input,geo.spans,t,geo.wallModel).wire;
        wires.push(w);
        last=await cached.stepRight(w);
        const baseline=await fresh.stepRight(w);
        assert.deepEqual(last.curves,baseline.curves);
        prior.pairSelector(w);
        assert.deepEqual(cached.pairSelector.selectedPairs,prior.pairSelector.selectedPairs);
        assert(last.selectedPairCount<=Math.min(10,w.configs.length));
      }
      const frames=Array.from(spline.pairs.values()).flatMap(pair=>pair.frames);
      assert(frames.some(frame=>spline.contactCache.has(frame.rs)));
      assert(last.curves.length);
      const reversed=simulatorPageSettings({...input,leftMethod:id,rightMethod:'echoSpline'});
      const final=await estimateFinalMaps(reversed,geo.domain,wires);
      assert.deepEqual(last.curves,final.echoSpline.curves);
    }finally{for(const c of [cached,fresh,prior])c.close();}
  });
}
