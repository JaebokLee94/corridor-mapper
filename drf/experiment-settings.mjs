import {upperMapRevision} from './upper-map-revision.mjs?v=20261208-upper-map-speed';
import {randomJointCovRevision, randomSignalsRevision, signalWallArm, randomOmitRevision, supportsOmitMotion, randomDriftRevision, supportsDriftMotion, randomDirectionalRevision, supportsDirectionalMotion, randomFormationRevision, randomWallReadoutRevision, randomWallReadoutFor, randomPoseReadoutRevision, denseEchoPoseRevision, denseEchoRecovery, nearEchoRevision, supportsNearEcho, independentPoseRevision, usesIndependentPoseRevision, supportsIndependentPose} from './near-echo-revision.mjs?v=20261209-joint-direct&accuracy=20261212&pose=echo-gru1&wall=random-jointcov1';
import {upperRouteRevision} from './upper-route-revision.mjs?v=20261207-spaced-fit';
import {PAPER_SETTINGS,fleetMotionRevision,closeFleetMotionRevision} from './paper-preset.mjs?v=20261209-joint-direct';
import {wall100Revision} from './map-calibration.mjs?v=20261207-spaced-fit';
import {isSpatialInitializer} from './echospline-spatial.mjs?v=20261204-derived';
import { DEFAULT_INPUT, normalizeInput } from './scenario.mjs?v=20261209-joint-direct';

import { rightMethods, canonicalRightMethod, usesUpperTrainedSlam, layeredSlamMode, isSplineSlam } from './right-methods.mjs?v=20261207-short-gaps';
import { computationDevice } from './compute-device.mjs?v=20261207-general-wall100';

// Links to the removed upper-wall corridor route open the random route with the same seed.
export function simulatorPageSettings(raw={}) {
  if ((raw.scene ?? 'layered') === 'layered' && raw.wallSide === 'upper' && !raw.route)
    raw={...raw,route:'random'};
  return simulatorSettings(raw);
}

// Shared links and new UI runs use 100 m. Unversioned recorded inputs retain their original geometry.
export function simulatorSettings(raw={}) {
  // Shared research links open the browser Direct estimator. Archived runs retain their recorded protocol in experimentSettings.
  if (raw.rightMethod==='spline-slam-bank' || raw.rightMethod==='spline-slam-predict' ||
      (raw.rightMethod==='spline-slam-range' && raw.directBank===true))
    raw={...raw,rightMethod:'spline-slam-range',directBank:false,directPredict:false};
  // Shared links to the retired reference open the independent upper-wall route.
  // Recorded research replays still use their original experimentSettings.
  if(raw.scene==='paper-upper')raw={...PAPER_SETTINGS,...raw,scene:'layered',wallSide:'upper',route:'random',trajectory:undefined};
  const layered=(raw.scene??'layered')==='layered';
  const independent=layered && raw.wallSide==='upper' && raw.route!=='straight';
  const fleetRevision=raw.wallSide==='upper'?closeFleetMotionRevision:fleetMotionRevision;
  const poseRevision = raw.rightMethod === 'spline-slam' && denseEchoRecovery(Number(raw.vehicles ?? DEFAULT_INPUT.vehicles),raw.route,Number(raw.sigmaD ?? DEFAULT_INPUT.sigmaD))
    ? denseEchoPoseRevision : independentPoseRevision;
  const vehicles = Number(raw.vehicles ?? DEFAULT_INPUT.vehicles);
  const wallRevision = raw.rightMethod === 'spline-slam' && vehicles === 10 ? randomJointCovRevision
    : signalWallArm(raw.rightMethod,vehicles) ? randomSignalsRevision
    : supportsOmitMotion(raw.rightMethod,vehicles) ? randomOmitRevision
    : supportsDriftMotion(raw.rightMethod,vehicles) ? randomDriftRevision : supportsDirectionalMotion(raw.rightMethod,vehicles)
    ? randomDirectionalRevision : raw.rightMethod === 'spline-slam-range' && vehicles === 10 ? randomFormationRevision : randomWallReadoutRevision;
  return experimentSettings({...raw,randomWallReadoutRevision:wallRevision,randomPoseReadoutRevision,upperMapRevision,independentPoseRevision:poseRevision,echoPoseRevision:nearEchoRevision,fleetMotionRevision:layered?fleetRevision:undefined,routeRevision:independent?upperRouteRevision:undefined,wallLengthM:100,driveToWallEnd:true,driveFromEntrance:true,mapCalibration:wall100Revision,
    ...(isSplineSlam(canonicalRightMethod(raw.rightMethod))?{slamForwardOnly:true,slamInitialHeading:false,requireInitialV1Heading:false}:{})});
}

// A SLAM comparison changes the physical trajectory used by both estimators.
export function experimentSettings(raw={}) {
  const predict=raw.rightMethod==='spline-slam-predict' ||
    (raw.rightMethod==='spline-slam-range' && raw.directBank===true && raw.directPredict===true);
  const bank=predict || raw.rightMethod==='spline-slam-bank' || (raw.directBank===true && raw.rightMethod==='spline-slam-range');
  const method=bank?'spline-slam-range':canonicalRightMethod(raw.rightMethod);
  // New runs use forward motion, including links to the retired bidirectional experiment.
  const input=normalizeInput({...raw,rightMethod:method,trajectory:undefined});
  if(raw.mapCalibration===wall100Revision && [3,10].includes(input.vehicles) && (!raw.splineInitializer || raw.splineInitializer==='spatial-tangent-20261204'))input.mapCalibration=wall100Revision;
  const forward=isSplineSlam(method) && (bank || raw.slamForwardOnly===true || raw.trajectory==='slam-general-forward');
  if(forward){
    // The simulated route is unchanged. Only the legacy estimator constrains its direction.
    if(bank){
      if(input.scene!=='layered' || input.wallSide!=='upper' || ![3,10].includes(input.vehicles) || input.snapshots>100)
        throw new RangeError((predict?'Direct Predict':'Direct Bank C')+' needs an upper wall, 3 or 10 vehicles and 1–100 snapshots.');
      input.directBank=true;
      if(predict)input.directPredict=true;
      input.slamInitialHeading=true;
    }else input.slamForwardOnly=true;
    if(input.scene==='layered')input.trajectory=input.route==='straight'?'slam-layered-straight':input.route==='random'?'slam-layered-random':'slam-layered-forward';
  }
  const trajectory=forward?'slam-general-forward':raw.trajectory==='slam-upper-varied' ? 'slam-upper-forward' : (raw.trajectory??'slam-upper-forward');
  if(usesUpperTrainedSlam({...input,rightMethod:method,trajectory})) input.trajectory=trajectory;
  const spacing=Number(raw.echoKnotM??2), support=raw.echoSupportM==null || raw.echoSupportM===''?null:Number(raw.echoSupportM);
  if(![2,4].includes(spacing)||(support!==null && !(support>=1 && support<=12)))throw new RangeError('Use 2 or 4 m knots and 1–12 m support reach.');
  computationDevice(raw,raw.rightMethod);
  if(raw.echoBackend && raw.echoBackend!=='auto')input.echoBackend=raw.echoBackend;
  if(raw.computeDevice && raw.computeDevice!=='auto')input.computeDevice=raw.computeDevice;
  if(spacing!==2)input.echoKnotM=spacing;
  const usesLegacyDefault=raw.splineInitializer!=null && !isSpatialInitializer(raw.splineInitializer) && support===8;
  if(support!==null && !usesLegacyDefault)input.echoSupportM=support;
  if(raw.splineInitializer!=null){
    if(!isSpatialInitializer(raw.splineInitializer) && !['range-rate','common-tangent'].includes(raw.splineInitializer))throw new RangeError('Unknown EchoSpline initializer');
    input.splineInitializer=raw.splineInitializer;
  }
  const upper=usesUpperTrainedSlam({...input,rightMethod:method});
  const trained=upper || !!layeredSlamMode({...input,rightMethod:method});
  for(const key of ['cnnMapStride','pairMapStride',...(trained?[]:['slamMapStride'])]){
    if(raw[key]==null)continue;
    const stride=Number(raw[key]);
    if(!(Number.isSafeInteger(stride)&&stride>=1))throw new RangeError('Map update stride must be a positive integer');
    input[key]=stride;
  }
  if(raw.pairWarmupFrames!=null){
    const warmup=Number(raw.pairWarmupFrames);
    if(!(Number.isSafeInteger(warmup)&&warmup>=0))throw new RangeError('Pair-map warm-up must be a nonnegative number of snapshots');
    input.pairWarmupFrames=warmup;
  }
  if(raw.cnnResidualWeight!=null){
    const weight=Number(raw.cnnResidualWeight);
    if(!(weight>=0&&weight<=1))throw new RangeError('Use a CNN residual weight between zero and one');
    input.cnnResidualWeight=weight;
  }
  if(!trained && raw.slamPoseSteps!=null){
    const steps=Number(raw.slamPoseSteps);
    if(!(Number.isInteger(steps)&&steps>=0&&steps<=4))throw new RangeError('Use zero to four SLAM position refinements');
    input.slamPoseSteps=steps;
  }
  if(!Object.hasOwn(rightMethods,method))throw new RangeError('Unknown right-hand comparison method');
  if(!forward && method==='spline-slam-range' && (upper || raw.slamInitialHeading===true))input.slamInitialHeading=true;
  if(method!=='wmp')input.rightMethod=method;
  if(raw.upperMapRevision===upperMapRevision && input.mapCalibration===wall100Revision && input.scene==='layered' && input.wallSide==='upper' && input.sigmaP===0 && input.sigmaD===.4 && input.specular && (input.lambda0===0 || input.roughness===0) && input.fleetMotionRevision===closeFleetMotionRevision && (input.route==='straight' || input.routeRevision===upperRouteRevision))input.upperMapRevision=upperMapRevision;
  if(usesIndependentPoseRevision(raw.independentPoseRevision) && supportsIndependentPose(input,layeredSlamMode(input)) &&
      (raw.independentPoseRevision!==denseEchoPoseRevision || (method==='spline-slam' && denseEchoRecovery(input.vehicles,layeredSlamMode(input),input.sigmaD))))input.independentPoseRevision=raw.independentPoseRevision;
  if(raw.echoPoseRevision===nearEchoRevision && supportsNearEcho(input,layeredSlamMode(input)))input.echoPoseRevision=nearEchoRevision;
  const calibratedRandomRoute = input.independentPoseRevision === independentPoseRevision &&
    input.trajectory === 'slam-layered-random' && input.snapshots === 100 && input.wallLengthM === 100 &&
    input.driveFromEntrance && input.driveToWallEnd && input.sigmaP === 0 && input.sigmaD === .4 &&
    input.resolution === .6 && input.specular && (input.lambda0 === 0 || input.roughness === 0);
  if (calibratedRandomRoute) {
    if (raw.randomPoseReadoutRevision === randomPoseReadoutRevision && input.vehicles === 10 &&
        input.echoPoseRevision === nearEchoRevision) input.randomPoseReadoutRevision = randomPoseReadoutRevision;
    if (raw.randomWallReadoutRevision && randomWallReadoutFor(input,raw.randomWallReadoutRevision))
      input.randomWallReadoutRevision = raw.randomWallReadoutRevision;
  }
  return input;
}
