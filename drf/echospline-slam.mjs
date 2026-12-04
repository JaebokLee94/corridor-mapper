import {estimateStartX} from './slam-range-profile.mjs';
import {spatialInitializer} from './echospline-spatial.mjs?v=20261204-derived';
import { EchoSpline } from './echospline.mjs?v=20261204-derived';
import {echoFamilyDefaults} from './right-methods.mjs?v=20261204-derived';
import { solve } from './pspt-math.mjs';

const matrix = (n, diagonal=0) => Array.from({length:n}, (_,i) =>
  Array.from({length:n}, (_,j) => i===j ? diagonal : 0));
const add = (a,b) => [a[0]+b[0],a[1]+b[1]];
const median = a => {
  a.sort((x,y)=>x-y);
  const k=a.length>>1;
  return a.length%2 ? a[k] : (a[k-1]+a[k])/2;
};

// A horizontal first-wall approximation gives r_ij + sign*(u_iy+u_jy) ≈ z_i+z_j,
// z_i=distance of the initial vehicle from the wall. Only relative heights are used.
function seedOffsets(frames,n,sign,x) {
  const samples=new Map();
  for(const {moves,links} of frames) for(const {i,j,paths} of links){
    const lengths=paths.map(p=>p.dHat).filter(r=>r>0);
    if(!lengths.length)continue;
    const id=i*n+j;
    if(!samples.has(id))samples.set(id,[]);
    const r=Math.min(...lengths),dx=x?x[i]+moves[i][0]-x[j]-moves[j][0]:0;
    samples.get(id).push((x?Math.sqrt(Math.max(0,r*r-dx*dx)):r)+sign*(moves[i][1]+moves[j][1]));
  }
  const h=matrix(n,1e-6),b=Array(n).fill(0);
  for(const [id,values] of samples){
    const i=Math.floor(id/n),j=id%n,r=median(values);
    h[i][i]++;h[j][j]++;h[i][j]++;h[j][i]++;b[i]+=r;b[j]+=r;
  }
  const z=solve(h,b);
  return z.map((v,i)=>[x?.[i]??0,sign*(z[0]-v)]);
}

function fitMap(frames,offsets,options){
  const spline=new EchoSpline(options),rows=[];
  for(const {t,moves,links} of frames){
    const poses=moves.map((u,i)=>add(offsets[i],u));
    const configs=links.map(({i,j,paths})=>{
      const a=poses[i],b=poses[j];
      if(paths.length)rows.push({i,j,a,b});
      return {i:i+1,j:j+1,pHat_i:a,pHat_j:b,paths};
    });
    spline.observe({t,configs});
  }
  return {map:spline.estimate(true),rows};
}

// Given the current wall and stationary-point assignments, the range derivative
// w.r.t. either endpoint p is (p-q)/|p-q|. Fix vehicle 1 to remove translation.
function poseUpdate(state,offsets){
  const matches=state.map.fit?.matches;
  if(!matches?.length)return null;
  const n=2*(offsets.length-1),h=matrix(n,1),b=Array(n).fill(0);
  for(const {observationIndex,x,y,e} of matches){
    const {i,j,a,b:receiver}=state.rows[observationIndex];
    const row=[];
    for(const [id,p] of [[i,a],[j,receiver]]){
      if(id===0)continue;
      const dx=p[0]-x,dy=p[1]-y,d=Math.hypot(dx,dy);
      if(d<1e-9)continue;
      const k=2*(id-1);
      row.push([k,dx/d],[k+1,dy/d]);
    }
    const w=1/Math.hypot(1,e/.25);
    for(const [k,v] of row){
      b[k]-=w*v*e;
      for(const [l,u] of row)h[k][l]+=w*v*u;
    }
  }
  const d=solve(h,b),norm=Math.max(1, ...offsets.slice(1).map((_,k)=>Math.hypot(d[2*k],d[2*k+1])/.75));
  if(Math.max(...d.map(Math.abs))<.002)return null;
  return offsets.map((p,k)=>k ? [p[0]+d[2*k-2]/norm,p[1]+d[2*k-1]/norm] : p);
}

// Compare complete re-fits on the same prefix, penalizing unmatched measured echoes.
function dataCost(map){
  const matches=map.fit?.matches;
  if(!matches?.length)return Infinity;
  if(Number.isFinite(map.fit.rangeLoss))return map.fit.rangeLoss;
  const missing=.0625*(Math.hypot(1,1.5/.25)-1);
  return matches.reduce((s,m)=>s+.0625*(Math.hypot(1,m.e/.25)-1),0)
    +(map.rangeCount-matches.length)*missing;
}

/**
 * Echo-only, unknown-start SLAM with measured odometry in common axes (m).
 * stepSensor({t,moves[V][2],links:[{i,j,paths}]}) takes cumulative displacement
 * from each vehicle's own start, zero-based link IDs and measured path lengths.
 * The first vehicle starts at (0,0). For a fixed prefix, alternate a complete
 * EchoSpline fit with a damped pose step; accept only decreasing range loss.
 * Initialization/pose ambiguity can persist. An unoriented horizontal trajectory
 * without a known wall side admits a reflected solution.
 * Each map update may fit a second wall for a profile-derived start proposal,
 * then refits at most poseSteps times. Each pose solve costs O(matches + V³).
 * The profile search compares O(V²) link pairs across L trial shifts, with
 * O(T log T) work and O(T) scratch per comparison for T received frames.
 */
export class EchoSplineSlam {
  constructor({vehicles,upper=false,spacing=2,support,initializer=spatialInitializer,stationaryCandidates,
    mapStride=echoFamilyDefaults.slamMapStride,finalT,poseSteps=echoFamilyDefaults.slamPoseSteps}={}){
    if(!Number.isInteger(vehicles)||vehicles<2||vehicles>20||!Number.isInteger(mapStride)||mapStride<1||
       !Number.isInteger(poseSteps)||poseSteps<0||poseSteps>4)throw new RangeError('Invalid SLAM dimensions or update budget');
    this.n=vehicles;this.options={upper,spacing,support,initializer,stationaryCandidates};
    this.mapStride=mapStride;this.finalT=finalT;this.poseSteps=poseSteps;
    this.frames=[];this.offsets=null;this.curves=[];this.ambiguous=false;
  }
  stepSensor({t,moves,links}){
    if(t!==this.frames.length+1||moves.length!==this.n||moves.some(p=>p.length!==2||!p.every(Number.isFinite)))
      throw new RangeError('SLAM requires consecutive measured displacements for all vehicles');
    if(!links.every(({i,j,paths})=>Number.isInteger(i)&&Number.isInteger(j)&&i>=0&&i<j&&j<this.n&&
         Array.isArray(paths)&&paths.every(p=>Number.isFinite(p.dHat))))throw new RangeError('Invalid SLAM echo links');
    this.frames.push({t,moves,links});
    const update=t>=5&&(t===5||t===this.finalT||(t-5)%this.mapStride===0);
    if(update){
      let offsets=this.offsets??seedOffsets(this.frames,this.n,1);
      let state=fitMap(this.frames,offsets,this.options),cost=dataCost(state.map);
      if(!this.options.upper&&!this.offsets){
        const lower=seedOffsets(this.frames,this.n,-1),alt=fitMap(this.frames,lower,this.options),other=dataCost(alt.map);
        if(other<cost-1e-8){offsets=lower;state=alt;cost=other;}
        else if(Math.abs(other-cost)<1e-8 && alt.map.fit?.sign!==state.map.fit?.sign){
          state.map={...state.map,ambiguous:true,fit:undefined,curves:[]};
        }
      }
      if(this.options.initializer===spatialInitializer && t>=21){
        const sign=state.map.fit?.sign??1,x=estimateStartX(this.frames,this.n,sign);
        if(x){
          const proposal=seedOffsets(this.frames,this.n,sign,x);
          const trial=fitMap(this.frames,proposal,this.options),loss=dataCost(trial.map);
          if(loss<cost){offsets=proposal;state=trial;cost=loss;}
        }
      }
      for(let k=0;k<this.poseSteps&&state.map.fit;k++){
        const next=poseUpdate(state,offsets);
        if(!next)break;
        const trial=fitMap(this.frames,next,this.options),loss=dataCost(trial.map);
        if(loss>=cost-1e-9)break;
        offsets=next;state=trial;cost=loss;
      }
      if(state.map.fit)this.offsets=offsets;
      this.curves=state.map.curves;this.ambiguous=!!state.map.ambiguous;
    }
    return {curves:this.curves,candidates:[],mapUpdated:update,ambiguous:this.ambiguous,
      estimatedPoses:this.offsets?moves.map((u,i)=>add(u,this.offsets[i])):[]};
  }
  // Simulator adapter. First positions are differenced separately for each
  // vehicle; only the first vehicle's origin is used, after fitting, for display.
  step(wire){
    const measured=new Map();
    for(const {i,j,pHat_i,pHat_j} of wire.configs){
      measured.set(i,pHat_i);measured.set(j,pHat_j);
    }
    const ids=this.vehicleIds??[...measured.keys()].sort((a,b)=>a-b);
    if(measured.size!==this.n || ids.some(id=>!measured.has(id)))
      throw new RangeError('SLAM requires a measured displacement for each vehicle');
    const indices=this.indices??new Map(ids.map((id,k)=>[id,k]));
    const links=wire.configs.map(({i,j,paths})=>{
      const a=indices.get(i),b=indices.get(j);
      return {i:Math.min(a,b),j:Math.max(a,b),paths};
    });
    const positions=ids.map(id=>measured.get(id)),first=this.first??positions.map(p=>p.slice());
    const moves=positions.map((p,i)=>[p[0]-first[i][0],p[1]-first[i][1]]);
    const result=this.stepSensor({t:wire.t,moves,links}),origin=first[0];
    this.first=first;this.vehicleIds=ids;this.indices=indices;
    return {...result,curves:result.curves.map(line=>line.map(p=>add(p,origin))),
      estimatedPoses:result.estimatedPoses.map(p=>add(p,origin))};
  }
}
