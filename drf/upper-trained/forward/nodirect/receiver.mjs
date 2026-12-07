// Forward random-route upper-wall receiver. The world-frame start survey enters
// at t=1 only. Each subsequent update consumes the measured bistatic ranges.
import {UpperMotion,edgeRows} from './motion.mjs';
import {HoughWall} from './wall.mjs';
import motionWeights from './motion-weights.mjs';
import wallWeights from './wall-weights.mjs';
export function createRecovery({vehicles,finalT=100}){
 if(![3,10].includes(vehicles))throw new RangeError('Forward upper-wall training supports 3 or 10 vehicles.');
 let motion,wall,curves=[],t=0,heard=false;
 return {step(wire){
  if(wire.t!==t+1||wire.t>finalT)throw new RangeError('Expected a consecutive observation.');
  if(!motion){const starts=wire.slamKnownStarts;if(!Array.isArray(starts)||starts.length!==vehicles||starts.some(p=>p.length!==2||!p.every(Number.isFinite)))throw Error('Missing surveyed starts.');
   motion=new UpperMotion(starts,motionWeights);wall=new HoughWall(wallWeights,vehicles);}
  t=wire.t;const edges=edgeRows(wire,vehicles),estimatedPoses=motion.step(edges);
  heard||=edges.some(row=>row.some(v=>v[2]>0));wall.observe(estimatedPoses,edges);
  if(heard&&(t===1||t===5||t===finalT||(t>5&&(t-5)%8===0)))curves=wall.curves();
  // Keep the surveyed first fix exact even when neural residuals cancel to one ULP.
  return {estimatedPoses:t===1?motion.starts.map(p=>p.slice()):estimatedPoses,curves};
 }};
}
