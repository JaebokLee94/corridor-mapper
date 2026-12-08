// Frozen residual correction of the public independent No Direct baseline.
import {observations} from '../layered/vehicle.mjs';
import {PhysicalMap} from '../layered/physical.mjs';
import {UpperEnvelope} from '../spaced-echo/envelope-wall.mjs';
import envelopeWeights from '../spaced-echo/wall-weights.mjs';
import {EchoSpline} from '../../../echospline.mjs?v=20261208-upper-map-speed';
import {PoseWall,createEchoFrameReader} from '../independent-echo/fusion.mjs?v=20261209-shared-compute';
import {TemporalPairObserver} from './observer.mjs';
import {PairCorrection} from './runtime.mjs?v=20261209-shared-compute';
import * as w0 from './wideaux-weights.mjs';
import * as w1 from './basisaux-weights.mjs';
const models=[w0,w1], coefficients=[0.375, 0.375];
const enabled = new Set(["random:10", "random:3", "straight:10", "straight:3", "upper:10", "upper:3"]);

// Input: the public No Direct step receiver and its geometry-free operating settings.
// The online wall receives corrected current and historical foci and present echo ranges.
export async function refinePairEcho(native,{vehicles,wallMode,finalT=100,echoFrame=createEchoFrameReader(vehicles)}){
  if(!enabled.has(wallMode+':'+vehicles))return native;
  const wall=new PoseWall(wallMode,finalT,{EchoSpline,PhysicalMap,UpperEnvelope,envelopeWeights});
  // Lateral scan registration passed development only for corridor following with ten vehicles.
  let lateral;
  if (wallMode==='upper' && vehicles===10) {
    const [{LateralRegistration}, {default:weights}] = await Promise.all([
      import('./lateral/lateral.mjs'), import('./lateral/weights.mjs')
    ]);
    lateral = new LateralRegistration(vehicles,weights);
  }
  let correction;
  return {step(wire){
    const prev=native.step(wire);
    if(wire.t===1)correction=new PairCorrection(models,coefficients,wire.slamKnownStarts,{TemporalPairObserver});
    const forward=correction.stepFeatures(echoFrame(wire),prev.estimatedPoses);
    const estimatedPoses=lateral ? lateral.step(wire,prev.estimatedPoses,forward) : forward;
    return {...prev,estimatedPoses,curves:wall.step(wire,estimatedPoses,observations(wire,vehicles,false))};
  }};
}
