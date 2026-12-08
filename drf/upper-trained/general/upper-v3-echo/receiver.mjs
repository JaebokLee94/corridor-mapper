// Upper-only No Direct tracker: a single fleet survey in world metres, followed
// by pairwise reflected lengths. The training weights are shared across fleets.
// The declared route selects a temporal input bit; no trajectory or wall enters.
import {observations} from '../layered/vehicle.mjs';
import {PhysicalMap} from '../layered/physical.mjs';
import {EchoSpline} from '../../../echospline.mjs?v=20261208-upper-map-speed';
import {EchoGraphMotion} from './observed-motion.mjs';
import {TemporalResidual} from './temporal-motion.mjs';
import graphWeights from './motion-weights.mjs';
import temporalWeights from './temporal-weights.mjs';

export function createRecovery({vehicles, mode, wallMode, finalT=100}) {
 if (mode!=='spline-slam' || ![3,10].includes(vehicles) || !['upper','random'].includes(wallMode)) {
  throw new RangeError('Expected the upper-wall echo-only survey with three or ten vehicles.');
 }
 const graph=new EchoGraphMotion(graphWeights),temporal=new TemporalResidual(temporalWeights,wallMode);
 const wall=new PhysicalMap(EchoSpline,'upper');
 let last=0,heard=false,curves=[];
 return {step(wire) {
  if(wire.t!==last+1 || wire.t>finalT)throw new RangeError('Expected consecutive observations.');
  const e=observations(wire,vehicles,false),estimatedPoses=temporal.step(graph.step(wire,e),e);
  heard ||= wire.configs.some(c=>c.paths.some(p=>Number.isFinite(p.dHat)&&p.dHat>0));
  wall.observe(estimatedPoses,wire);
  const t=wire.t;
  if(heard && (t===1 || t===5 || (t>5 && (t-5)%8===0) || t===finalT))curves=wall.curves();
  last=t;
  return {estimatedPoses,curves};
 }};
}
