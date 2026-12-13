import {createOmitUpdate} from './update.mjs?v=signals1';
import {bundleCorrection} from './bundle.mjs';
import {createPoseMap} from '../random-field/receiver.mjs?v=formation1';
import * as native from '../random-field/features.mjs';
import {pose,wall} from './weights.mjs';
import {createFormationFilter} from './infer.mjs?v=direction1';
import {createFusionFeatures} from './features.mjs';
import {applyFusion,createTransport} from './transport.mjs';

// The network's pair order is (1,2), (1,3), ... (n-1,n). Receiver packets
// may omit or permute pairs. Missing observations have no range residual.
function ordered(n,rows,read){
  const values=new Array(n*(n-1)/2);
  for(const r of rows){
    const i=Math.min(r.i,r.j)-1,j=Math.max(r.i,r.j)-1;
    values[i*(2*n-i-1)/2+j-i-1]=read(r);
  }
  return values;
}

// Per-run state. At time t, use W_pre(t-1) to update centroid, orientation
// and body coordinates. Use the resulting positions to fit a second wall.
// The three learned weights are functions of the observed prefix only.
// Inputs: N x 2 metres, measured pair ranges and preliminary map polylines.
// Outputs keep the existing support, curve metadata and map refresh cadence.
export function createFormationUpdate(n,model=pose,direct=true,joint=false,omitModel=null){
  const refine=omitModel?createOmitUpdate(n,direct,omitModel):null;
  const locate=createFormationFilter(model,{forward:true});
  const features=createFusionFeatures(native);
  const physical=locate.mapPoses?null:createPoseMap();
  const transport=createTransport(wall),history=[];
  let prior,output;
  return (wire,report,before)=>{
    const echoes=ordered(n,wire.configs,c=>c.paths.map(r=>r.dHat));
    for(let k=0;k<echoes.length;k++)echoes[k]??=[];
    const ranges=direct?ordered(n,wire.slamDirectRanges,r=>r.dHat):null;
    const estimatedPoses=locate(report.estimatedPoses,echoes,ranges,prior);
    const {curves}=report;
    prior=curves;
    if(physical){
      physical.observe(estimatedPoses,wire);
      history.push(features.observe(estimatedPoses,wire));
    }else{
      // Rebuild from the observed prefix on each map refresh. Store only
      // the ranges used by the fit, O(T N²) packets plus reflected paths.
      const {t,configs,slamDirectRanges}=wire;
      history.push(direct?{t,configs,slamDirectRanges}:{t,configs});
    }
    if(!curves.length)output=undefined;
    if(before){
      const fit=physical??createPoseMap();
      const rows=physical?history:locate.mapPoses().map((p,i)=>{
        fit.observe(p,history[i]);
        return features.observe(p,history[i]);
      });
      const columns=features.build(curves,fit.curves(),rows,n,direct);
      const dy=transport(native.grid(before),columns);
      const initial=applyFusion(curves,dy);
      if(joint){
        const residual=bundleCorrection(initial,rows,n);
        for(let j=0;j<dy.length;j++)dy[j]+=residual[j];
      }
      output={curves:joint?applyFusion(curves,dy):initial};
      for(const key of ['supportedCurves','interpolatedCurves']){
        if(report[key])output[key]=report[key]===curves?output.curves:applyFusion(report[key],dy);
      }
    }
    const result={...report,...output,estimatedPoses};
    return refine?refine(wire,result,curves,!!before):result;
  };
}
