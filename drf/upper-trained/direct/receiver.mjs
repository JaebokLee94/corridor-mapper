import {DirectFeatures} from './features.mjs';
import {Motion} from './runtime.mjs?v=20261207-forward';
import {UpperWallReadout} from './upper-wall.mjs?v=20261207-forward';
import {recoverRangeShape} from '../../range-recovery/survey-shape.mjs';
// Causal, range-only forward pass, shared by the independently trained route models.
export function createDirectReceiver({vehicles:n,sigmaD=.4,finalT},{models,weights,gain,cut,decodeModes,Features=DirectFeatures,modelWeights,mapModelWeights}){
  let feat,heads,anchor,map,curves=[];const publish=t=>t===1||t===finalT||t===100||(t>=5&&(t-5)%8===0);
  return {step(w){
    if(w.t===1){
      if(!Number.isFinite(w.slamAnchorHeadingRad))throw Error('V1 initial heading required');
      anchor=w.slamAnchorStart.slice();feat=new Features(n,anchor,w.slamAnchorHeadingRad);
      heads=models.map(m=>new Motion(m,n));map=new UpperWallReadout(anchor,{...weights,cut},decodeModes);
    }
    const x=feat.step(w).x,p=heads.map(h=>h.step(x,anchor));
    function average(weights) {
      const mass=weights?.reduce((a,b)=>a+b,0)??p.length;
      return p[0].map((a,i)=>a.map((_,j)=>p.reduce((s,z,k)=>s+z[i][j]*(weights?.[k]??1),0)/mass));
    }
    const raw=average(modelWeights);
    const v=gain;
    const fit=v?recoverRangeShape(raw,w.slamDirectRanges,{first:w.t===1,sd:sigmaD,priorSD:.8}):raw;
    const poses=raw.map((p,i)=>p.map((u,j)=>u+v*(fit[i][j]-u)));
    const e=Array.from({length:n},()=>Array.from({length:n},()=>[0,0,0]));
    for(const {i,j,paths} of w.configs){
      const z=paths.map(p=>p.dHat).filter(v=>Number.isFinite(v)&&v>0).sort((a,b)=>a-b);
      if(z.length)e[i-1][j-1]=e[j-1][i-1]=[z[0],z[1]??z[0],z.length];
    }
    // Wall weights were trained on a specific causal pose ensemble.
    map.observe(mapModelWeights?average(mapModelWeights):raw,e);
    if(publish(w.t))curves=map.curves();
    return {estimatedPoses:poses,curves};
  }};
}
