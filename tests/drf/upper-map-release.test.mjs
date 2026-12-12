import test from 'node:test';
import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import {dirname,normalize,join} from 'node:path/posix';
import {runtimeFiles} from '../../tools/pages-manifest.mjs';
import {simulatorSettings} from '../../drf/experiment-settings.mjs';
import {echoProtocol,estimateFinalMaps} from '../../drf/echo-comparison.mjs';
import {generateScenario} from '../../drf/scenario.mjs';
import {createPSPTEvaluator} from '../../drf/pspt-evaluate.mjs';
import {workerMethod} from '../../drf/method-client.mjs';

test('Pages includes also the literal lazy imports of each published module', () => {
  const root=new URL('../../',import.meta.url),files=new Set(runtimeFiles);
  for(const file of runtimeFiles.filter(p=>p.endsWith('.mjs'))){
    const source=readFileSync(new URL(file,root),'utf8');
    for(const [,target] of source.matchAll(/\bimport\(\s*['"](\.{1,2}\/[^'"]+\.mjs(?:\?[^'"]+)?)['"]\s*\)/g)){
      const path=normalize(join(dirname(file),target.split('?')[0]));
      assert(files.has(path),file+' dynamically imports '+path+' which GitHub Pages does not ship');
    }
  }
});

test('known-position estimators send the upper-map revision to ordinary workers only on supported sensors',async () => {
  const controls={scene:'layered',wallSide:'upper',sigmaP:0,sigmaD:.4,specular:true,roughness:0,lambda0:0,snapshots:100};
  for(const route of ['upper','straight','random'])for(const vehicles of [3,10]){
    const args={...controls,vehicles,...(route==='upper'?{}:{route})};
    for(const diff of [{sigmaD:.8},{sigmaP:.2},{specular:false},{roughness:2,lambda0:10}])
      assert.equal(simulatorSettings({...args,...diff}).upperMapRevision,undefined);
    for(const id of ['echoSpline','spline-cnn-fast','wmp','gat','gat-range-fit','pair-ridge','pair-gbdt','pair-extra-trees']){
      const left=id==='echoSpline',opts=simulatorSettings({...args,rightMethod:left?'wmp':id});
      assert.equal(opts.upperMapRevision,'upper-map-speed-fit-20261208');
      let init;
      const worker={postMessage(data){init=data;queueMicrotask(()=>worker.onmessage({data:{type:'initialized',requestId:data.requestId}}));},terminate(){}};
      const client=workerMethod(worker,left?'echoSpline':'guarded',opts,[0,100,-20,50]);
      await client.ready;
      assert.equal(init.upperMapRevision,opts.upperMapRevision);
      assert.equal(init.wallConfiguration,route==='upper'?'upper':'upper-'+route);
      client.close();
    }
  }
});

test('rugged wall recovery keeps its checkpoint when a shared link explicitly carries the current residual weight',()=>{
  for(const vehicles of [3,10]){
    const raw={scene:'layered',wallSide:'upper',route:'random',vehicles,snapshots:100,rightMethod:'spline-cnn-fast',sigmaP:0,sigmaD:.4,specular:true,roughness:0,lambda0:0};
    const base=echoProtocol(simulatorSettings(raw));
    const shared=echoProtocol(simulatorSettings({...raw,cnnMapStride:base.guarded.mapUpdateStride,cnnResidualWeight:base.guarded.residualWeight}));
    assert.equal(shared.guarded.revision,base.guarded.revision);
    assert.equal(shared.echoSpline.revision,base.echoSpline.revision);
  }
});

test('rugged wall recovery reconstructs the steep wall in the reported ten-vehicle scene',async()=>{
  const input=simulatorSettings({scene:'layered',wallSide:'upper',route:'random',vehicles:10,snapshots:100,
    seed:2945710961,sigmaP:0,sigmaD:.4,sigmaM:10.3,deltaM:6,sigmaDGeometry:2.73,deltaD:1,
    roughness:0,lambda0:0,cellStep:.02,resolution:.6,specular:true,grid:150,band:4,perimeter:'exact',
    driveToWallEnd:true,driveFromEntrance:true,fleetMotionRevision:'independent-motion-v3',
    routeRevision:'vehicle-paths-v3',wallLengthM:100,mapCalibration:'entrance-wall100-20261207',
    splineInitializer:'spatial-tangent-20261204',rightMethod:'spline-cnn-fast',
    upperMapRevision:'upper-map-speed-fit-20261208',computeDevice:'cpu'});
  const scene=await generateScenario(input);
  const {guarded}=await estimateFinalMaps(input,scene.domain,scene.wire);
  const frame={t:input.snapshots,...guarded,curveMethod:'spline-cnn-fast'};
  const {mapF1}=createPSPTEvaluator(scene).step(frame,{diagnostics:{}}).interpolation.rawMap;
  // The original multiscale receiver scored 0.79, the narrow residual-only readout 0.20.
  assert.ok(mapF1>.60,`Whole-wall F1 was ${mapF1}`);
});
