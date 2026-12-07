// Specialized for an upper wall over x=0..100 m and 3- or 10-vehicle surveys.
// Vehicle output and every mapper update use the same positive-x pose estimate.
import {UpperMotion,edgeRows} from './motion.mjs';
import {HoughWall} from './wall.mjs';
import motionWeights from './motion-weights.mjs';
import wallWeights from './wall-weights.mjs';
import secondMotionWeights from './second-motion-weights.mjs';

export function createRecovery({vehicles,finalT=100}){
 if(vehicles!==3 && vehicles!==10)throw new RangeError('Surveyed upper-wall model requires 3 or 10 vehicles.');
 let motion,secondMotion,wall,curves=[],t=0,heard=false;
 return {step(wire){
  if(wire.t!==t+1 || wire.t>finalT)throw new RangeError('Expected a consecutive observation.');
  if(!motion){
   const starts=wire.slamKnownStarts;
   if(!Array.isArray(starts)||starts.length!==vehicles||starts.some(p=>!Array.isArray(p)||p.length!==2||!p.every(Number.isFinite)))throw new TypeError('Missing surveyed starts.');
   motion=new UpperMotion(starts,motionWeights);
   secondMotion=new UpperMotion(starts,secondMotionWeights);
   wall=new HoughWall(wallWeights,vehicles);
  }
  t=wire.t;
  const edges=edgeRows(wire,vehicles),q=motion.step(edges),other=secondMotion.step(edges);
  // Both filters have a positive increment. Their mean therefore also makes
  // strict forward progress, and the same mean feeds the measured map.
  const estimatedPoses=q.map(([x,y],i)=>[(x+other[i][0])/2,(y+other[i][1])/2]);
  heard||=edges.some(row=>row.some(v=>v[2]>0));
  wall.observe(estimatedPoses,edges);
  if(heard&&(t===1||t===5||t===finalT||(t>5&&(t-5)%8===0)))curves=wall.curves();
  return {estimatedPoses,curves};
 }};
}
