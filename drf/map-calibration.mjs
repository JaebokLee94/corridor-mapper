import {usesUpperRouteModel} from './upper-route-revision.mjs?v=20261207-spaced-fit';
import model from './models/wall100-calibration.mjs';
import upperRouteModels from './models/wall100-revised-upper.mjs';
import upperRouteFit from './models/upper-route-fit-v3.mjs';
// A bistatic ellipse with foci a,b and path length d has covariance-form
// Q=((d²-|b-a|²)I+(b-a)(b-a)ᵀ)/4. Its two tangent points for a normal n
// are m ± Qn/sqrt(nᵀQn). Accumulate their measured positions by tangent slope.
// O(5 * measured echoes) updates. Maps contain only touched half-metre bins.
const slopes=[-1.6,-.6,0,.6,1.6];
const clip=(v,a,b)=>Math.max(a,Math.min(b,v));
export class TangentEvidence {
  constructor(){this.votes=slopes.map(()=>new Map());}
  observe({configs}){
    for(const {pHat_i:a,pHat_j:b,paths} of configs){
      const dx=b[0]-a[0],dy=b[1]-a[1],mx=(a[0]+b[0])/2,my=(a[1]+b[1])/2;
      for(const {dHat:d} of paths){
        const e=d*d-dx*dx-dy*dy;
        if(d<=0 || e<=0)continue;
        for(let k=0;k<slopes.length;k++){
          const nx=-slopes[k],dot=dx*nx+dy,denom=2*Math.sqrt(e*(nx*nx+1)+dot*dot);
          const qx=(e*nx+dx*dot)/denom,qy=(e+dy*dot)/denom;
          for(const sign of [-1,1]){
            const x=Math.round(2*(mx+sign*qx)),y=Math.round(2*(my+sign*qy));
            let column=this.votes[k].get(x);
            if(!column)this.votes[k].set(x,column=new Map());
            column.set(y,(column.get(y)??0)+1);
          }
        }
      }
    }
  }
  at(x,y,slope){
    let k=0;
    for(let i=1;i<slopes.length;i++)if(Math.abs(slopes[i]-slope)<Math.abs(slopes[k]-slope))k=i;
    let sum=0,mass=0,near=0;
    const col=Math.round(x*2);
    for(let ix=col-2;ix<=col+2;ix++){
      const entries=this.votes[k].get(ix);if(!entries)continue;
      const cy=y+slope*(ix/2-x),iy=Math.round(2*cy);
      for(let j=iy-6;j<=iy+6;j++){
        const count=entries.get(j);if(!count)continue;
        const delta=j/2-cy,weight=count/(1+delta*delta)/(1+Math.abs(ix-col));
        mass+=weight;sum+=weight*delta;if(Math.abs(delta)<=.75)near+=weight;
      }
    }
    return [mass?sum/mass:0,near/(mass||1),Math.log1p(mass)/4];
  }
}
// Translation-equivariant features of the method's own curve. All neighbors
// belong to the map estimated from the available prefix. Windows are in metres.
export function mapFeatures(line,evidence) {
  const last=line.length-1,idx=[0,0,0,0];
  return line.map(([x,y],i)=>{
    const offset=[-5,-1,1,5].map((dist,k)=>{
      const target=x+dist;
      while(idx[k]<last && line[idx[k]+1][0]<=target)idx[k]++;
      const l=idx[k],r=Math.min(l+1,last),a=line[l],b=line[r];
      const t=clip((target-a[0])/(b[0]-a[0]||1),0,1);
      return a[1]+t*(b[1]-a[1])-y;
    });
    const [farLeft,left,right,farRight]=offset,slope=clip((right-left)/2,-4,4);
    const [shift,near,mass]=evidence?evidence.at(x,y,slope):[0,0,0];
    return [1,slope,Math.abs(slope),clip((left+right)/2,-2,2),clip((farLeft+farRight)/4,-3,3),
      shift,shift*near,shift*Math.min(2,mass),near,mass,Math.min(1,(x-line[0][0])/5),Math.min(1,(line[last][0]-x)/5)];
  });
}
export function adjustCurves(curves,evidence,weights){
  if(!weights)return curves;
  return curves.map(line=>{
    if(line.length<2 || line.some((p,i)=>i && p[0]<line[i-1][0]))return line;
    const feats=mapFeatures(line,evidence);
    return line.map(([x,y],i)=>[x,y+clip(weights.reduce((s,w,k)=>s+w*feats[i][k],0),-2,2)]);
  });
}

export const wideFitRevision='wide-fit-20261213';
// Robust height residuals in the mapFeatures basis, trained on both speed profiles.
// Pair estimators use curve shape alone and never reintroduce discarded ranges.
const wideWeights={
  'spline-cnn-fast-3':[0.322611815,-0.01227363,0.381326225,0.410547175,0.01809038,0.080026695,0.099889435,-0.038493255,-0.108169965,-0.2132067,-0.085043845,-0.09464289],
  'spline-cnn-fast-10':[1.50529261,-0.019169585,0.28891474,0.374312535,-0.01935955,0.085320295,0.137739445,-0.09033433,-0.00191013,-0.185225055,-0.647340015,-0.700434825],
  'pair-gbdt-10':[1.79532868,-0.04625351,0.428006295,0.84567333,-0.058759375,0.0,0.0,0.0,0.0,0.0,-0.71304582,-1.13558176],
  'pair-extra-trees-10':[2.296628965,-0.029333995,0.47175711,0.84188946,-0.05331082,0.0,0.0,0.0,0.0,0.0,-0.760496635,-1.594696665],
};
export const wall100Revision='entrance-wall100-20261207';
export function wallConfiguration(input) {
  if(input.route==='free')return 'upper-free';
  if(input.wallConfiguration)return input.wallConfiguration;
  if(input.scene==='paper-upper')return 'paper-upper';
  if(input.scene!=='layered')return undefined;
  return input.route==='straight'?'upper-straight':input.route==='random'?'upper-random':input.wallSide;
}

// Apply only the candidate frozen for the declared configuration and fleet range.
// Model selection is external; online inference never scores a candidate against a wall.
export function calibrationFor(input,id){
  if(input.wideFitRevision===wideFitRevision){
    const weights=wideWeights[id+'-'+input.vehicles];
    if(!weights)return null;
    const fixed=id==='spline-cnn-fast' && input.vehicles===10;
    return {choice:wideFitRevision,weights,...(fixed?{side:'upper',reach:4}:{})};
  }
  if(input.mapCalibration!==wall100Revision || ![3,10].includes(input.vehicles))return null;
  const env=wallConfiguration(input),choices=model.selection[id];
  // The straight route has one physical revision; recorded curved routes carry their revision.
  const currentUpper=env==='upper-straight' || ((env==='upper' || env==='upper-random') && input.routeRevision==='vehicle-paths-v3');
  const sharedFit=currentUpper?upperRouteFit.methods[id]:undefined;
  const routeModel=usesUpperRouteModel(input.routeRevision)?upperRouteModels[id]?.[env]:undefined;
  const checkpointConfig=routeModel?'upper':env;
  const choice=choices?.[routeModel?.source==='common'?'common':checkpointConfig];
  if(!choice || choice==='raw')return null;
  const mode=choice.toLowerCase(),match=mode.match(/(?:auto|declared)([248])$/);
  const offset=(choice.startsWith('threshold')?Number(choice.slice(9)):0)+(routeModel?.thresholdDelta??0);
  const key=choice.startsWith('pooled')?'pooled':/^special[01]/.test(choice)?checkpointConfig:null;
  const gain=choice.endsWith('0.5')?.5:1;
  return {choice,env,checkpointConfig,common:choices.common,upperRouteFit:!!sharedFit,routeWeights:sharedFit?.weights??routeModel?.weights,
    reach:input.echoSupportM??sharedFit?.reach??(match?Number(match[1]):undefined),
    side:mode.includes('declared')?(env==='both'?'both':env==='lower'?'lower':'upper'):undefined,
    cnnHead:mode.includes('cnnhead')?model.cnnHead:undefined,
    pairRefit:choice.startsWith('pairRefit'),offset,weights:key?model.weights[id][key].map(w=>w*gain):null};
}

export function createMapCorrection(policy,id){
  if(!policy?.weights&&!policy?.routeWeights)return null;
  const evidence=id.startsWith('pair-')?null:new TangentEvidence();
  let previous,corrected;
  return {observe(wire){evidence?.observe(wire);},apply(map){
    if(!map.curves)return map;
    if(map.curves!==previous){
      previous=map.curves;
      const base=adjustCurves(previous,evidence,policy.weights);
      corrected=adjustCurves(base,evidence,policy.routeWeights);
    }
    return {...map,curves:corrected};
  }};
}
