// Direct receiver for upper-wall vehicle-paths-v3. The only surveyed input is
// V1 at t=1. Subsequent frames contain pairwise direct and reflected ranges.
// Returns positive-x vehicle tracks and a prefix-only physical wall estimate.
import {canRegister,fillMissingLinks} from '../layered/link-geometry.mjs';
import {observations} from '../layered/vehicle.mjs';
import {MetricLanes} from '../layered/straight-metric.mjs';
import {MetricSpeed} from '../layered/roadbank.mjs';
import laneWeights from './lane-weights.mjs';
import speedWeights from './speed-weights.mjs';
import {localGeometry} from './features.mjs';
import {PhysicalMap} from '../layered/physical.mjs';
import {EchoSpline} from '../../../echospline.mjs?v=20261208-upper-map-speed';
import {DirectVehicle} from './vehicle.mjs';
import {Registration} from './registration.mjs';
import {PoseRefinement} from './refinement.mjs';
import motion from './motion-weights.mjs';
import residual from './refinement-weights.mjs';
import priors from './motion-prior.mjs';

export function createRecovery({vehicles, mode, wallMode, finalT=100, sigmaD=.4}){
 if(mode!=='spline-slam-range' || ![3,10].includes(vehicles) || !['upper','random','straight'].includes(wallMode)){
  throw new RangeError('Upper Direct receiver requires 3 or 10 vehicles on an upper-wall route.');
 }
 const map=new PhysicalMap(EchoSpline,'upper');
 const refinement=wallMode==='upper'?new PoseRefinement(residual,vehicles):null;
 let model,registration,lanes,speed,anchor,t=0,heard=false,curves=[],last;
 return {step(wire){
  if(wire.t!==t+1 || wire.t>finalT)throw new RangeError('Expected a consecutive observation.');
  t=wire.t;
  if(t===1){
   anchor=wire.slamAnchorStart;
   if(!Array.isArray(anchor)||anchor.length!==2||!anchor.every(Number.isFinite))throw new TypeError('Missing V1 survey.');
  }
  // A partial initial graph can be metrically registered only if the measured
  // links constrain the formation. Until then only the surveyed vehicle is reported.
  const rawLinks=wire.slamDirectRanges??[],full=rawLinks.length===vehicles*(vehicles-1)/2;
  const edges=(!full||!model)?observations(wire,vehicles,true):null;
  if(!model){
   const start=[anchor[0]+.94*(t-1),anchor[1]];
   if(!canRegister(edges))return {estimatedPoses:Array.from({length:vehicles},(_,i)=>i===0?start:null),curves};
   model=new DirectVehicle(motion,vehicles,start);
   if(wallMode==='straight'){
    lanes=new MetricLanes(laneWeights,vehicles,start);speed=new MetricSpeed(speedWeights);
   }else registration=new Registration(priors[wallMode],start);
  }
  let packet=wire;
  if(!full){
   // Complete unobserved link lengths from the previous estimated shape,
   // or from current link stress when registration has just become possible.
   fillMissingLinks(edges,last,distances=>localGeometry(distances,Array(vehicles).fill(0),anchor));
   const links=[];for(let i=0;i<vehicles;i++)for(let j=i+1;j<vehicles;j++){
    links.push({i:i+1,j:j+1,dHat:edges[i][j][5]});
   }
   packet={...wire,slamDirectRanges:links};
  }
  const initial=model.step(packet);
  let estimatedPoses;
  if(lanes){
   const measured=edges??observations(wire,vehicles,true);
   const fixed=lanes.step(initial,measured),moving=speed.step(fixed,measured);
   estimatedPoses=fixed.map(([x,y],i)=>[(x+moving[i][0])/2,y]);
  }else{
   estimatedPoses=registration.step(initial,model.feat.shape,model.lastFeatures);
   if(refinement)estimatedPoses=refinement.step(registration.predictors,estimatedPoses);
  }
  if(t===1)estimatedPoses[0]=wire.slamAnchorStart.slice();
  last=estimatedPoses;
  heard||=wire.configs.some(row=>row.paths.some(z=>z.dHat>0));
  map.observe(estimatedPoses,wire);
  if(heard && (t===1 || t===5 || t===finalT || (t>5 && (t-5)%8===0)))curves=map.curves();
  return {estimatedPoses,curves};
 }};
}
