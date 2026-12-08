// Both upper paths share a single echo-trained graph and measured-range map.
// The optional Direct refinement corrects formation geometry; only V1 was surveyed.
import {canRegister} from '../layered/link-geometry.mjs';
import {LayeredVehicle,observations} from '../layered/vehicle.mjs';
import {MetricLanes} from '../layered/straight-metric.mjs';
import {PhysicalMap} from '../layered/physical.mjs';
import {LayeredMap} from '../layered/map.mjs';
import {EchoSpline} from '../../../echospline.mjs?v=20261208-upper-map-speed';
import {HoughWall} from '../nodirect/wall.mjs';
import motion from './motion-weights.mjs';
import lane from './lane-weights.mjs';
import {wall,physicalModes,separate} from './policy.mjs';

export function createRecovery({mode,vehicles,wallMode,finalT=100}){
 if(!['upper','random'].includes(wallMode)||![3,10].includes(vehicles))throw new RangeError('Independent upper routes support 3 or 10 vehicles.');
 const direct=mode==='spline-slam-range',physical=physicalModes.includes(wallMode+'-'+Number(direct));
 const graph=new LayeredVehicle(motion,vehicles,direct,separate?wallMode:'upper');
 let t=0,anchor,map,metric,initialMeanY,curves=[],heard=false,registered=false;
 return {step(wire){
  if(wire.t!==t+1||wire.t>finalT)throw new RangeError('Expected a consecutive observation.');
  t=wire.t;
  if(t===1){
   anchor=(direct?wire.slamAnchorStart:wire.slamKnownStarts?.[0])?.slice();
   if(!Array.isArray(anchor)||anchor.length!==2||!anchor.every(Number.isFinite))throw new TypeError('Missing initial survey');
   map=physical?new PhysicalMap(EchoSpline,'upper'):new LayeredMap(HoughWall,wall,vehicles,direct,'upper',anchor);
  }
  const edges=observations(wire,vehicles,direct);let measured=wire;
  if(direct&&!registered){
   const first=[anchor[0]+(t-1)*motion.speed,anchor[1]];
   if(!canRegister(edges))return {estimatedPoses:Array.from({length:vehicles},(_,j)=>j?null:first),curves};
   measured={...wire,slamAnchorStart:first};metric=new MetricLanes(lane,vehicles,first);registered=true;
  }
  let estimatedPoses=graph.step(measured,edges);
  if(direct){
   const y=estimatedPoses.reduce((s,p)=>s+p[1],0)/vehicles;initialMeanY??=y;
   const shift=y-initialMeanY;
   estimatedPoses=metric.step(estimatedPoses,edges).map(([x,v])=>[x,v+shift]);
  }
  heard||=edges.some(r=>r.some(s=>s[4]>0));if(physical)map.observe(estimatedPoses,wire);else map.observe(estimatedPoses,edges);
  if(heard&&(t===1||t===5||t===finalT||(t>5&&(t-5)%8===0)))curves=map.curves();
  return {estimatedPoses,curves};
 }};
}
