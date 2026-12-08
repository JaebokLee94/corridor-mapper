// The all-vehicle survey anchors a causal forward-motion estimate. Only current
// identified pairs of upper-wall reflections enter after the initial survey.
import {observations} from '../layered/vehicle.mjs';
import {PhysicalMap} from '../layered/physical.mjs';
import {EchoSpline} from '../../../echospline.mjs?v=20261208-upper-map-speed';
import {EchoGraphMotion} from '../upper-v3-echo/observed-motion.mjs';
import {TemporalResidual} from './temporal-motion.mjs';
import {createRecovery as straightRecovery} from '../spaced-straight/receiver.mjs?v=20261208-upper-map-speed';
import graphWeights from './motion-weights.mjs';
import expandedGraph from './motion-expanded.mjs';
import expandedTemporal from './temporal-expanded.mjs';
import temporalWeights from './temporal-weights.mjs';
import {UpperEnvelope} from './envelope-wall.mjs';
import wallWeights from './wall-weights.mjs';

export function createRecovery({vehicles,mode,wallMode,finalT=100,lateralCorrection=null,buildWall=true}) {
 if (mode!=='spline-slam' || ![3,10].includes(vehicles) || !['upper','random','straight'].includes(wallMode)) {
  throw new RangeError('Expected an upper-wall survey with three or ten vehicles.');
 }
 if(wallMode==='straight')return straightRecovery({vehicles,mode,wallMode,finalT,buildWall});
 const graph=new EchoGraphMotion(graphWeights);
 const temporal=new TemporalResidual(temporalWeights,wallMode);
 const secondGraph=new EchoGraphMotion(expandedGraph);
 const secondTemporal=new TemporalResidual(expandedTemporal,wallMode);
 const wall=buildWall?new PhysicalMap(EchoSpline,'upper'):null;
 const correction=(buildWall && wallMode==='random')?new UpperEnvelope(wallWeights):null;
 let last=0,heard=false,curves=[];
 return {
  step(wire) {
   const t=wire.t;
   if(t!==last+1 || t>finalT)throw new RangeError('Expected consecutive observations.');
   const edges=observations(wire,vehicles,false);
   const a=temporal.step(graph.step(wire,edges),edges);
   const b=secondTemporal.step(secondGraph.step(wire,edges),edges);
   const nativePoses=a.map(([x,y],i)=>[(x+b[i][0])/2,(y+b[i][1])/2]);
   const estimatedPoses=lateralCorrection?lateralCorrection.step(wire,nativePoses):nativePoses;
   if(wall)heard ||=edges.some(row=>row.some(edge=>edge[4]>0));
   wall?.observe(estimatedPoses,wire);
   correction?.observe(estimatedPoses,edges);
   if (heard && (t===1 || t===5 || (t>5 && (t-5)%8===0) || t===finalT)) {
    const raw=wall.curves();
    curves=correction?correction.correct(raw):raw;
   }
   last=t;
   return {estimatedPoses,curves};
  }
 };
}
