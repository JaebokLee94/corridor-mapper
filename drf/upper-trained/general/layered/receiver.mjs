// Frozen development policy for 100 m upper, lower, two-sided and straight
// layered environments. Live inference receives only the permitted current packet.
import {canRegister} from './link-geometry.mjs';
import {LayeredVehicle,observations} from './vehicle.mjs';
import {NormalMap} from './normal-map.mjs';
import {PhysicalMap} from './physical.mjs';
import {EchoSpline} from '../../../echospline.mjs?v=20261208-upper-map-speed';
import {LayeredMap} from './map.mjs';
import {HoughWall} from '../nodirect/wall.mjs';
import {RoadBank,MetricSpeed} from './roadbank.mjs';
import {MetricLanes} from './straight-metric.mjs';
import {WallProfileMotion} from './profile.mjs';
import {motionWeights,wallWeights,bankWeights,profileWeights,laneWeights,speedWeights,physicalSides,normalSides,profileSides} from './policy.mjs';

export function createRecovery({mode,vehicles,wallMode,finalT=100}){
 if(!['upper','lower','both','straight'].includes(wallMode)||![3,10].includes(vehicles))
  throw new RangeError('A supported layered configuration with 3 or 10 vehicles is required.');
 const direct=mode==='spline-slam-range';
 const key=wallMode+'-'+Number(direct),physical=physicalSides.includes(key),normal=normalSides.includes(key);
 const straight=wallMode==='straight',road=straight&&!direct&&bankWeights;
 const engine=new LayeredVehicle(motionWeights,vehicles,direct,wallMode);
 let map,specialist,profile,lanes,metricSpeed,curves=[],t=0,anchor,heard=false,registered=false;
 return {step(wire){
  if(wire.t!==t+1||wire.t>finalT)throw new RangeError('Expected a consecutive observation.');
  t=wire.t;
  if(t===1){
   anchor=(direct?wire.slamAnchorStart:wire.slamKnownStarts?.[0])?.slice();
   if(!anchor||anchor.length!==2||!anchor.every(Number.isFinite))throw new TypeError('Missing initial survey');
   if(!direct&&(!Array.isArray(wire.slamKnownStarts)||wire.slamKnownStarts.length!==vehicles||wire.slamKnownStarts.some(p=>!Array.isArray(p)||p.length!==2||!p.every(Number.isFinite))))throw new TypeError('Missing start survey');
   map=physical?new PhysicalMap(EchoSpline,wallMode):normal?new NormalMap(wallMode):new LayeredMap(HoughWall,wallWeights,vehicles,direct,wallMode,anchor);
   if(road)specialist=new RoadBank(wire.slamKnownStarts,bankWeights);
   if(straight&&direct&&laneWeights)lanes=new MetricLanes(laneWeights,vehicles,anchor);
   if(straight&&direct&&speedWeights)metricSpeed=new MetricSpeed(speedWeights);
   if(!straight&&profileWeights&&profileSides.includes(key))profile=new WallProfileMotion(profileWeights,wallMode,direct);
  }
  const e=observations(wire,vehicles,direct);let measured=wire;
  if(direct&&!registered){
   const v1=[anchor[0]+(t-1)*motionWeights.speed,anchor[1]];
   if(!canRegister(e))return {estimatedPoses:Array.from({length:vehicles},(_,i)=>i?null:v1),curves};
   measured={...wire,slamAnchorStart:v1};registered=true;
   if(lanes&&t>1)lanes=new MetricLanes(laneWeights,vehicles,v1);
  }
  let estimatedPoses=specialist?specialist.step(e):engine.step(measured,e);
  if(profile)estimatedPoses=profile.step(estimatedPoses,e);
  if(lanes)estimatedPoses=lanes.step(estimatedPoses,e);
  if(metricSpeed)estimatedPoses=metricSpeed.step(estimatedPoses,e);
  heard||=e.some(row=>row.some(ray=>ray[4]>0));
  if(physical)map.observe(estimatedPoses,wire);else map.observe(estimatedPoses,e);
  if(heard&&(t===1||t===5||t===finalT||(t>5&&(t-5)%8===0)))curves=map.curves();
  return {estimatedPoses,curves};
 }};
}
