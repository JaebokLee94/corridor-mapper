// A single surveyed pose and bearing at t=0, then echoes and current direct ranges.
// All temporal buffers are causal. Calibrated on random-motion upper-wall training
// only. Positions and the upper map are reported in the initial world frame.
import models from './selected.mjs';
import weights from './wall-weights.mjs';
import config from './direct-config.mjs';
import {DirectFeatures} from './features.mjs';
import {Motion} from './runtime.mjs';
import {UpperWallReadout} from './upper-wall.mjs';
import {recoverRangeShape} from '../../range-recovery/survey-shape.mjs';
export function createRecovery({vehicles:n,sigmaD=.4,finalT}){
  let feat,heads,anchor,map,curves=[];const publish=t=>t===1||t===finalT||t===100||(t>=5&&(t-5)%8===0);
  return {step(w){
    if(w.t===1){
      if(!Number.isFinite(w.slamAnchorHeadingRad))throw Error('V1 initial heading required');
      anchor=w.slamAnchorStart.slice();feat=new DirectFeatures(n,anchor,w.slamAnchorHeadingRad);
      heads=models.map(m=>new Motion(m,n));map=new UpperWallReadout(anchor,{...weights,cut:config.cut});
    }
    const x=feat.step(w).x,p=heads.map(h=>h.step(x,anchor));
    const raw=p[0].map((a,i)=>a.map((_,j)=>p.reduce((s,z)=>s+z[i][j],0)/p.length));
    const v=Number(config.gain[n]??config.gain);
    const fit=v?recoverRangeShape(raw,w.slamDirectRanges,{first:w.t===1,sd:sigmaD,priorSD:.8}):raw;
    const poses=raw.map((p,i)=>p.map((u,j)=>u+v*(fit[i][j]-u)));
    const e=Array.from({length:n},()=>Array.from({length:n},()=>[0,0,0]));
    for(const {i,j,paths} of w.configs){
      const z=paths.map(p=>p.dHat).filter(v=>Number.isFinite(v)&&v>0).sort((a,b)=>a-b);
      if(z.length)e[i-1][j-1]=e[j-1][i-1]=[z[0],z[1]??z[0],z.length];
    }
    map.observe(raw,e);
    if(publish(w.t))curves=map.curves();
    return {estimatedPoses:poses,curves};
  }};
}
