import {usesKnownWallReadout,knownWallCurves} from './slam-wall.mjs?v=20261204-surveyed-fleet';
import {SlamOdometry} from './slam-odometry.mjs';
import {alignRangeShape,directObjective,motionRangeSeed,rangeShape,rangeWeight} from './slam-direct-ranges.mjs';
import {estimateStartX} from './slam-range-profile.mjs';
import {spatialInitializer} from './echospline-spatial.mjs?v=20261204-derived';
import { EchoSpline } from './echospline.mjs?v=20261207-general-wall100';
import {echoFamilyDefaults} from './right-methods.mjs?v=20261207-entrance100';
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
function poseUpdate(state,offsets,directFrames){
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
  if(directFrames)directObjective(directFrames,offsets,h,b);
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
 * SLAM with common-axis measured odometry (m). stepSensor accepts
 * {t,moves[V][2],links:[{i,j,paths}],knownStarts?,anchorStart?,directRanges?,odomVariance?}.
 * In the known-start mode, t=1 supplies V world coordinates; each current pose
 * equals its surveyed start plus its causally filtered measured displacement.
 * Filtering is the identity at zero position noise. EchoSpline observes
 * those poses and reflected paths once per snapshot, O(V + links) input work.
 * In the unknown-start mode only t=1 may supply V1's known world anchor. moves are displacements from
 * each vehicle's first measurement; all sensor indices are zero-based. Optional
 * directRanges contain {i,j,dHat,sigmaD}, and odomVariance is the relative
 * displacement error variance per axis (m²). All returned positions/curves use
 * the anchor's world frame (or a zero origin for an unanchored sensor replay).
 * Each pose solve uses O(matches + direct measurements + V³) work and O(V²)
 * matrix storage. Echo profile alignment costs O(V² L T log T) at T frames and
 * L trial shifts. Separate direct-range shape and motion seeds use O(T V²) work.
 * A constant relative formation leaves direct-range rotation/reflection ambiguous.
 */
export class EchoSplineSlam {
  constructor({vehicles,upper=false,spacing=2,support,initializer=spatialInitializer,stationaryCandidates,
    useDirectRanges=false,allStartsKnown=false,sigmaP=0,sigmaD=.4,mapStride=echoFamilyDefaults.slamMapStride,finalT,poseSteps=echoFamilyDefaults.slamPoseSteps}={}){
    if(!Number.isInteger(vehicles)||vehicles<2||vehicles>20||!Number.isInteger(mapStride)||mapStride<1||
       !Number.isInteger(poseSteps)||poseSteps<0||poseSteps>4)throw new RangeError('Invalid SLAM dimensions or update budget');
    if(allStartsKnown&&useDirectRanges)throw new RangeError('The surveyed-fleet mode does not use direct ranges');
    this.n=vehicles;this.options={upper,spacing,support,initializer,stationaryCandidates};
    this.useDirectRanges=useDirectRanges;this.mapStride=mapStride;this.finalT=finalT;this.poseSteps=poseSteps;
    if(allStartsKnown){
      this.knownMap=new EchoSpline(this.options);
      this.odometry=new SlamOdometry(sigmaP);
      this.sigmaP=sigmaP;
      this.useKnownWallReadout=usesKnownWallReadout(initializer,spacing,support,sigmaP,sigmaD);
    }
    this.lastT=0;this.frames=[];this.offsets=null;this.curves=[];this.ambiguous=false;
  }
  stepSensor(packet){
    const {t,moves,links}=packet;
    if(t!==this.lastT+1||moves.length!==this.n||moves.some(p=>p.length!==2||!p.every(Number.isFinite)))
      throw new RangeError('SLAM requires consecutive measured displacements for all vehicles');
    if(!links.every(({i,j,paths})=>Number.isInteger(i)&&Number.isInteger(j)&&i>=0&&i<j&&j<this.n&&
         Array.isArray(paths)&&paths.every(p=>Number.isFinite(p.dHat))))throw new RangeError('Invalid SLAM echo links');
    const update=t>=5&&(t===5||t===this.finalT||(t-5)%this.mapStride===0);
    if(this.knownMap){
      const {knownStarts}=packet;
      if(t===1){
        if(!Array.isArray(knownStarts)||knownStarts.length!==this.n||
           Array.from(knownStarts).some(p=>!Array.isArray(p)||p.length!==2||!Number.isFinite(p[0])||!Number.isFinite(p[1])))
          throw new RangeError('SLAM without direct ranges requires every surveyed starting position at snapshot 1');
        if(moves.some(([x,y])=>x!==0||y!==0))throw new RangeError('Initial displacement from a surveyed start must be zero');
        this.knownStarts=knownStarts.map(p=>p.slice());
      }else if(knownStarts!==undefined)throw new RangeError('Surveyed starting positions are only accepted at snapshot 1');
      const displacement=this.odometry.step(moves);
      const poses=displacement.map((u,i)=>add(this.knownStarts[i],u));
      this.knownMap.observe({t,configs:links.map(({i,j,paths})=>({i:i+1,j:j+1,pHat_i:poses[i],pHat_j:poses[j],paths}))});
      if(update){
        const map=this.knownMap.estimate(this.useKnownWallReadout);
        this.curves=this.useKnownWallReadout?knownWallCurves(map,this.n,this.sigmaP):map.curves;
        this.ambiguous=!!map.ambiguous;
      }
      this.lastT=t;
      return {curves:this.curves,candidates:[],mapUpdated:update,ambiguous:this.ambiguous,
        anchorWorld:this.knownStarts[0].slice(),knownStartsWorld:this.knownStarts.map(p=>p.slice()),
        estimatedPoses:poses.map(p=>p.slice())};
    }
    const {anchorStart}=packet;
    if(anchorStart!==undefined&&(t!==1||!Array.isArray(anchorStart)||anchorStart.length!==2||!anchorStart.every(Number.isFinite)))
      throw new RangeError('A finite world anchor for V1 is only accepted at the first snapshot');
    const frame={t,moves,links};
    if(this.useDirectRanges){
      const {directRanges=[],odomVariance=0}=packet;
      if(!Array.isArray(directRanges)||!(Number.isFinite(odomVariance)&&odomVariance>=0))throw new RangeError('Invalid SLAM direct measurements');
      const seen=new Set();
      frame.odomVariance=odomVariance;
      frame.directRanges=directRanges.map(({i,j,dHat,sigmaD})=>{
        const key=i*this.n+j;
        if(!Number.isInteger(i)||!Number.isInteger(j)||i<0||i>=j||j>=this.n||!Number.isFinite(dHat)||
            !(Number.isFinite(sigmaD)&&sigmaD>=0)||seen.has(key))throw new RangeError('Invalid SLAM direct range');
        seen.add(key);
        return {i,j,dHat,sigmaD,weight:rangeWeight(sigmaD,odomVariance)};
      });
    }
    if(t===1)this.anchorWorld=anchorStart?.slice()??[0,0];
    this.frames.push(frame);this.lastT=t;
    if(update){
      const measuredCost=(map,starts)=>dataCost(map)+(this.useDirectRanges?directObjective(this.frames,starts):0);
      let offsets=this.offsets??seedOffsets(this.frames,this.n,1);
      let state=fitMap(this.frames,offsets,this.options),cost=measuredCost(state.map,offsets);
      const consider=proposal=>{
        const trial=fitMap(this.frames,proposal,this.options),loss=measuredCost(trial.map,proposal);
        if(loss<cost){offsets=proposal;state=trial;cost=loss;}
      };
      if(!this.options.upper&&!this.offsets){
        const lower=seedOffsets(this.frames,this.n,-1),alt=fitMap(this.frames,lower,this.options),other=measuredCost(alt.map,lower);
        if(other<cost-1e-8){offsets=lower;state=alt;cost=other;}
        else if(Math.abs(other-cost)<1e-8 && alt.map.fit?.sign!==state.map.fit?.sign){
          state.map={...state.map,ambiguous:true,fit:undefined,curves:[]};
        }
      }
      const motionSeed=this.useDirectRanges?motionRangeSeed(this.frames,this.n):null;
      if(motionSeed)consider(motionSeed);
      const shape=this.useDirectRanges?rangeShape(this.frames,this.n):null;
      let profileSeed=null;
      if((this.options.initializer===spatialInitializer||shape) && t>=21){
        const sign=state.map.fit?.sign??1,x=estimateStartX(this.frames,this.n,sign);
        if(x){
          profileSeed=seedOffsets(this.frames,this.n,sign,x);
          if(this.options.initializer===spatialInitializer)consider(profileSeed);
        }
      }
      if(shape&&(!this.offsets||profileSeed)){
        const target=profileSeed??offsets;
        for(const aligned of alignRangeShape(shape,target,!!profileSeed))consider(aligned);
      }
      for(let k=0;k<this.poseSteps&&state.map.fit;k++){
        const next=poseUpdate(state,offsets,this.useDirectRanges?this.frames:null);
        if(!next)break;
        const trial=fitMap(this.frames,next,this.options),loss=measuredCost(trial.map,next);
        if(loss>=cost-1e-9)break;
        offsets=next;state=trial;cost=loss;
      }
      if(state.map.fit)this.offsets=offsets;
      else if(motionSeed)this.offsets=motionSeed;
      this.curves=state.map.curves;this.ambiguous=!!state.map.ambiguous;
    }
    const origin=this.anchorWorld;
    return {curves:this.curves.map(line=>line.map(p=>add(p,origin))),candidates:[],mapUpdated:update,
      ambiguous:this.ambiguous,anchorWorld:origin.slice(),
      estimatedPoses:this.offsets?moves.map((u,i)=>add(add(u,this.offsets[i]),origin)):[add(moves[0],origin)]};
  }
  // Absolute odometry origins are discarded per vehicle. Legacy wires have no
  // surveyed anchor and retain the original first measured V1 display frame.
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
    let ranges,odomVariance,positionVariance;
    if(this.useDirectRanges){
      ranges=(wire.slamDirectRanges??[]).map(({i,j,dHat,sigmaD})=>{
        const a=indices.get(i),b=indices.get(j);
        return {i:Math.min(a,b),j:Math.max(a,b),dHat,sigmaD};
      });
      positionVariance=0;
      for(const {Sigma_i,Sigma_j} of wire.configs)for(const cov of [Sigma_i,Sigma_j])if(cov){
        const [xx,xy,yy]=cov;
        positionVariance=Math.max(positionVariance,(xx+yy+Math.hypot(xx-yy,2*xy))/2);
      }
      // Each endpoint contributes its current and initial position covariance.
      odomVariance=wire.t===1?0:2*(positionVariance+(this.firstVariance??0));
    }
    const result=this.stepSensor({t:wire.t,moves,links,knownStarts:this.knownMap?wire.slamKnownStarts:undefined,
      anchorStart:this.knownMap?undefined:wire.slamAnchorStart??(wire.t===1?first[0]:undefined),
      directRanges:ranges,odomVariance});
    if(wire.t===1)this.firstVariance=positionVariance;
    this.first=first;this.vehicleIds=ids;this.indices=indices;
    return result;
  }
}
