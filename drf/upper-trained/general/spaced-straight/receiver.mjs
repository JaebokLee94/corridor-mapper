// All surveyed starts (metres) and current echoes -> forward-only straight-lane
// positions and a causal physical upper-wall map.
import {StraightRangeTravel} from './travel.mjs';
import {PhysicalMap} from '../layered/physical.mjs';
import {observations} from '../layered/vehicle.mjs';
import {EchoSpline} from '../../../echospline.mjs';

export function createRecovery({vehicles,mode,wallMode,finalT=100}){
 if(mode!=='spline-slam' || wallMode!=='straight' || ![3,10].includes(vehicles))throw new RangeError('Expected straight upper-wall echoes and surveyed starts.');
 const map=new PhysicalMap(EchoSpline,'straight');
 let flow,starts,previous=0,t=0,heard=false,curves=[];
 return {step(wire){
  if(wire.t!==t+1 || t>=finalT)throw new RangeError('Expected a consecutive observation.');
  if(!t){
   starts=wire.slamKnownStarts.map(p=>p.slice());
   flow=new StraightRangeTravel(starts);
  }
  const edges=observations(wire,vehicles,false);
  const distance=flow.step(edges);
  previous=t?Math.max(previous+.015,distance):0;t++;
  const estimatedPoses=starts.map(([x,y])=>[x+previous,y]);
  heard||=wire.configs.some(c=>c.paths.some(p=>p.dHat>0));map.observe(estimatedPoses,wire);
  if(heard && (t===1 || t===5 || t===finalT || (t>5 && (t-5)%8===0)))curves=map.curves();
  return {estimatedPoses,curves};
 }};
}
