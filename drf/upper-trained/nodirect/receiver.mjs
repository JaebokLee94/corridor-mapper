// Surveyed all-vehicle starts [N,2] at t=1 and causal bistatic echoes [m].
// Field training and evaluation are restricted to ordinary upper walls, N=3/10.
import {UpperMotion,edgeRows} from './motion.mjs';
import {PlaneWall,HoughWall} from './wall.mjs';
export async function createRecovery({vehicles,finalT}){
 const {default:wallWeights}=vehicles===3?await import('./plane.mjs'):await import('./hough.mjs');
 let motion,wall,curves=[],t=0,heard=false;
 return {step(wire){
  if(wire.t!==++t)throw RangeError('Expected a consecutive observation.');
  if(!motion){const starts=wire.slamKnownStarts;if(!Array.isArray(starts)||starts.length!==vehicles||starts.some(p=>p.length!==2||!p.every(Number.isFinite)))throw Error('Missing surveyed starts.');
   motion=new UpperMotion(starts);wall=vehicles===3?new PlaneWall(wallWeights,vehicles):new HoughWall(wallWeights);}
  const edges=edgeRows(wire,vehicles),estimatedPoses=motion.step(edges);
  heard||=edges.some(row=>row.some(v=>v[2]>0));wall.observe(estimatedPoses,edges);
  if(heard&&(t===1||t===5||t===finalT||(t>5&&(t-5)%8===0)))curves=wall.curves();
  return {estimatedPoses,curves};
 }};
}
