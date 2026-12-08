// Upper-wall Direct estimator for the spaced 100 m fleet. All three routes
// use only the V1 initial position. Near-wall runs also refine the measured graph.
// Per-frame inputs are pair-indexed direct/echo ranges in metres. Output is
// N x 2 positions and prefix-only wall polylines; vehicle x increases strictly.
import {canRegister,fillMissingLinks} from '../layered/link-geometry.mjs';
import {observations} from '../layered/vehicle.mjs';
import {localGeometry} from '../upper-v3-direct/features.mjs';
import {DirectVehicle} from '../upper-v3-direct/vehicle.mjs';
import {PhysicalMap} from '../layered/physical.mjs';
import {EchoSpline} from '../../../echospline.mjs?v=20261208-upper-map-speed';
import {GraphProfile} from './graph-profile.mjs';
import {EntranceRegistration} from './entrance-model.mjs';
import {EntranceRank} from './entrance-rank.mjs';
import {MotionGate} from './motion-gate.mjs';
import {RayReadout,fuseWall} from './ray-readout.mjs';
import motionWeights from './motion-weights.mjs';
import profileWeights from './profile-weights.mjs';
import rankWeights from './joint-weights.mjs';
import rayWeights from './ray-weights.mjs';
import gateWeights from './gate-weights.mjs';
import prior from './entrance-prior.mjs';
import {DirectPoseCorrection} from './direct-correction.mjs';
import {StraightLanes} from './straight-lanes.mjs';

export function createRecovery({vehicles,mode,wallMode,finalT=100,directRefit=false,randomTenCorrection=null,independentObserver=null}){
 if(mode!=='spline-slam-range'||![3,10].includes(vehicles)||!['upper','random','straight'].includes(wallMode)){
  throw new RangeError('Spaced Direct requires a supported upper-wall fleet.');
 }
 const correction=directRefit?new DirectPoseCorrection(vehicles,wallMode):null;
 const physicalOnly=directRefit&&wallMode==='straight';
 const lanes=physicalOnly?new StraightLanes(vehicles):null;
 const physics=new PhysicalMap(EchoSpline,'upper'),rays=physicalOnly?null:new RayReadout(rayWeights,vehicles);
 const gate=new MotionGate(gateWeights),profile=new GraphProfile();
 let base,linked,orientation,rank,anchor,measured,previous,curves=[],heard=false,t=0;
 return {step(wire){
  if(wire.t!==t+1||wire.t>finalT)throw new RangeError('Expected a consecutive range packet.');
  t=wire.t;
  if(t===1){
   anchor=wire.slamAnchorStart?.slice();
   if(anchor?.length!==2||!anchor.every(Number.isFinite))throw new TypeError('Missing finite initial V1 position.');
  }
  const direct=wire.slamDirectRanges??[],complete=direct.length===vehicles*(vehicles-1)/2;
  const edges=(!complete||!base)?observations(wire,vehicles,true):null;
  if(!base){
   const start=[anchor[0]+.94*(t-1),anchor[1]];
   if(!canRegister(edges))return {estimatedPoses:Array.from({length:vehicles},(_,j)=>j===0?start:null),curves};
   base=new DirectVehicle(motionWeights,vehicles,start);
   linked=new DirectVehicle(profileWeights,vehicles,start);
   // Run range MDS once. Both recurrent filters see the same current shape.
   const extractor=base.feat;
   base.feat={step(packet){measured=extractor.step(packet);this.shape=extractor.shape;return measured;}};
   linked.feat={step(){return {f:profile.step(measured.f,measured.d),d:measured.d};}};
   orientation=new EntranceRegistration(prior.centres,prior,start);
   rank=new EntranceRank(rankWeights,prior,vehicles,start);
  }
  let packet=wire;
  if(!complete){
   fillMissingLinks(edges,previous,dist=>localGeometry(dist,Array(vehicles).fill(0),anchor));
   const links=[];for(let i=0;i<vehicles;i++)for(let j=i+1;j<vehicles;j++)links.push({i:i+1,j:j+1,dHat:edges[i][j][5]});
   packet={...wire,slamDirectRanges:links};
  }
  const a=base.step(packet),b=linked.step(packet),features=base.lastFeatures,distances=measured.d;
  const average=a.map(([x,y],i)=>[(x+b[i][0])/2,(y+b[i][1])/2]);
  const registered=orientation.step(average,base.feat.shape,features);
  const probability=gate.step(distances,features),phase=features[0][80];
  const strength=probability*(.15+.85*Math.sin(Math.PI*phase)**2);
  const corrected=rank.step(linked.lastFeatures,distances),mix=.4*probability;
  const estimatedPoses=average.map(([x,y],i)=>{
   const x0=(1-strength)*x+strength*registered[i][0];
   const qx=(1-mix)*x0+mix*corrected[i][0],qy=(1-mix)*y+mix*corrected[i][1];
   return [Math.max(previous?previous[i][0]+.015:-Infinity,qx),qy];
  });
  if(t===1)estimatedPoses[0]=anchor.slice();
  previous=estimatedPoses;
  heard||=wire.configs.some(row=>row.paths.some(z=>z.dHat>0));
  const refitted=correction?correction.step(wire,estimatedPoses):estimatedPoses;
  const reported=randomTenCorrection?randomTenCorrection.step(wire,refitted):refitted;
  const lanePoses=lanes?lanes.step(wire,reported):reported;
  const wallPoses=vehicles===10?lanePoses:reported;
  // Three ranges give a sparse wall projection. Keep the native mapping foci
  // there. For the live trajectory, bound the influence of weak lane fixes.
  const livePoses=lanePoses===reported?reported:reported.map(([x,y],i)=>{
   const dy=lanePoses[i][1]-y;
   return [x,y+dy/(1+(dy/1.2)**2)];
  });
  const fitted=independentObserver?.step(wire,livePoses);
  physics.observe(fitted??wallPoses,wire);rays?.observe(fitted??reported,features);
  if(heard&&(t===1||t===5||t===finalT||(t>5&&(t-5)%8===0))){
   curves=physicalOnly?physics.curves():fuseWall(physics.curves(),rays.curves(),probability<.5?1:.5);
   if(fitted)curves=independentObserver.map(curves);
  }
  return {estimatedPoses:fitted??livePoses,curves};
 }};
}
