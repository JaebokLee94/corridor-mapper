import {upperMapRevision} from './upper-map-revision.mjs?v=20261208-upper-map-speed';
import {randomJointCovRevision, randomSignalsRevision, signalWallArm, randomOmitRevision, supportsOmitMotion, randomDriftRevision, supportsDriftMotion, randomDirectionalRevision, supportsDirectionalMotion, randomFormationRevision, randomWallReadoutRevision, randomWallReadoutFor, randomPoseReadoutRevision, denseEchoPoseRevision, denseEchoRecovery, nearEchoRevision, supportsNearEcho, independentPoseRevision, usesIndependentPoseRevision, supportsIndependentPose} from './near-echo-revision.mjs?v=20261214-drive&accuracy=20261212&pose=echo-gru1&wall=reflectors1';
import {upperRouteRevision} from './upper-route-revision.mjs?v=20261207-spaced-fit';
import {PAPER_SETTINGS,fleetMotionRevision,closeFleetMotionRevision,freeRouteRevision} from './paper-preset.mjs?v=20261214-drive';
import {wall100Revision,wideFitRevision} from './map-calibration.mjs?v=20261214-drive';
import {echoFitRevision,isSpatialInitializer,spatialInitializer} from './echospline-spatial.mjs?v=20261213-consensus';
import {liveAPMode} from './ap-ranges.mjs?v=20261214-drive';
import {usesAP} from './slam-measurements.mjs?v=20261214-drive';
import { DEFAULT_INPUT, normalizeInput } from './scenario.mjs?v=20261214-drive';

import { supportsVehicleSelection,supportsWallMatching,wallMatchingRevision,isGeometryRevision,geometrySlamRevision, driveSlamRevision, isDriveSlam, freeSlamRevision, rightMethods, canonicalRightMethod, usesUpperTrainedSlam, layeredSlamMode, isSplineSlam } from './right-methods.mjs?v=20261214-drive&vehicle=1&geom=2&spans=1';
import { computationDevice } from './compute-device.mjs?v=20261214-drive&vehicle=1';

export const echoRegistrationRevision='echo-hypotheses-20261214';
export const echoRegistrationRevisions=Object.freeze([echoRegistrationRevision,'echo-window-20261214','echo-register-20261214']);
export const directMotionRevision='direct-motion-20261214';
export const pairFitRevision='pair-consensus-20261213';
export const customComparison=input=>!!(input.leftMethod && input.leftMethod!=='echoSpline') || input.rightMethod==='echoSpline';

// A slot is a display position. The native implementation still exposes the
// spline as echoSpline and its alternative estimator as guarded.
export function comparisonLane(input,slot){
  if(!customComparison(input))return {input,side:slot};
  const {leftMethod='echoSpline',leftSlamVariant,...base}=input;
  const left=slot==='echoSpline',id=left?leftMethod:canonicalRightMethod(input.rightMethod);
  const variant=left?leftSlamVariant:input.slamVariant;
  if(!usesAP(id,base.apMode,variant))delete base.apMode;
  if(left){
    // Normalize independently, so the other slot's SLAM model, map calibration
    // and sensor choices never select the model in this slot.
    Object.assign(base,{rightMethod:id==='echoSpline'?'wmp':id,slamVariant:variant??'geometry',
      slamModel:undefined,directBank:false,directPredict:false,trajectory:undefined,
      slamInitialHeading:false,slamForwardOnly:false,requireInitialV1Heading:false});
    const lane=simulatorSettings(base);
    // Reconstructing an archived left slot must not upgrade its Direct receiver.
    if(input.directMotionRevision!==directMotionRevision || !input.drivePastEnds)delete lane.directMotionRevision;
    if(lane.directMotionRevision && echoRegistrationRevisions.includes(input.echoRegistrationRevision))
      lane.echoRegistrationRevision=input.echoRegistrationRevision;
    else delete lane.echoRegistrationRevision;
    return {input:lane,side:id==='echoSpline'?'echoSpline':'guarded'};
  }
  if(id!=='spline-slam-range'||variant!=='motion'){
    delete base.directMotionRevision;
    delete base.echoRegistrationRevision;
  }
  if(id==='echoSpline')delete base.rightMethod;
  return {input:base,side:id==='echoSpline'?'echoSpline':'guarded'};
}

function comparisonSettings(raw){
  const {leftMethod='echoSpline',leftSlamVariant,...base}=raw;
  const id=canonicalRightMethod(leftMethod);
  if(id!=='echoSpline' && !Object.hasOwn(rightMethods,id))throw new RangeError('Unknown left-hand comparison method');
  if(base.rightMethod==='echoSpline')delete base.rightMethod;
  if(usesAP(id,raw.apMode,leftSlamVariant) && !usesAP(base.rightMethod,raw.apMode,base.slamVariant))delete base.apMode;
  const result=experimentSettings(base);
  if(raw.rightMethod==='echoSpline')result.rightMethod='echoSpline';
  if(id!=='echoSpline')result.leftMethod=id;
  if(isSplineSlam(id))result.leftSlamVariant=rightMethods[id].slamVariant??leftSlamVariant??'geometry';
  const left=comparisonLane({...result,apMode:raw.apMode,directMotionRevision:raw.directMotionRevision,echoRegistrationRevision:raw.echoRegistrationRevision},'echoSpline').input;
  if(left.directMotionRevision)result.directMotionRevision=left.directMotionRevision;
  if(left.echoRegistrationRevision)result.echoRegistrationRevision=left.echoRegistrationRevision;
  if(left.trajectory)result.trajectory=left.trajectory;
  if(left.apMode)result.apMode=left.apMode;
  if(left.pairFitRevision)result.pairFitRevision=left.pairFitRevision;
  return result;
}

// New job entry points reject retired sensors. Replaying saved frames uses
// experimentSettings with the recorded sensor contract.
export function checkLiveSlam(input){
  if(input?.leftMethod==='spline-slam'||input?.rightMethod==='spline-slam')
    throw new RangeError('This receiver is retired. Choose SLAM with inter-vehicle ranges.');
}

// Links to the removed upper-wall corridor route open the random route with the same seed.
export function simulatorPageSettings(raw={}) {
  if(raw.apMode)raw={...raw,apMode:liveAPMode(raw.apMode)};
  if ((raw.scene ?? 'layered') === 'layered' && raw.wallSide === 'upper' && !raw.route)
    raw={...raw,route:'random'};
  // A new page run chooses a trained receiver, even when a link predates the selector.
  const variant=raw.slamVariant??'geometry';
  if(raw.leftSlamVariant==='matching'&&!supportsWallMatching({...raw,rightMethod:raw.leftMethod}))
    raw={...raw,leftSlamVariant:'geometry'};
  return simulatorSettings({...raw,slamVariant:variant==='matching'&&!supportsWallMatching(raw)?'geometry':variant});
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
  // Previously saved free drives have a route revision but no separate path version.
  if(raw.route==='free' && !raw.routeRevision && raw.freeRouteRevision==null)
    raw={...raw,freeRouteRevision};
  const layered=(raw.scene??'layered')==='layered';
  // Previously recorded walks do not use the through route.
  const vehicles = Number(raw.vehicles ?? DEFAULT_INPUT.vehicles);
  // Only the ten-vehicle model improved wall F1 at both driving speeds.
  if(layered && (raw.route!=='free'||raw.freeRouteRevision))raw={...raw,drivePastEnds:true,directMotionRevision,
    echoRegistrationRevision:vehicles===10?echoRegistrationRevision:'echo-window-20261214'};
  const independent=layered && raw.wallSide==='upper' && raw.route!=='straight';
  const fleetRevision=raw.wallSide==='upper'?closeFleetMotionRevision:fleetMotionRevision;
  const poseRevision = raw.rightMethod === 'spline-slam' && denseEchoRecovery(Number(raw.vehicles ?? DEFAULT_INPUT.vehicles),raw.route,Number(raw.sigmaD ?? DEFAULT_INPUT.sigmaD))
    ? denseEchoPoseRevision : independentPoseRevision;
  const wallRevision = raw.rightMethod === 'spline-slam' && vehicles === 10 ? randomJointCovRevision
    : signalWallArm(raw.rightMethod,vehicles) ? randomSignalsRevision
    : supportsOmitMotion(raw.rightMethod,vehicles) ? randomOmitRevision
    : supportsDriftMotion(raw.rightMethod,vehicles) ? randomDriftRevision : supportsDirectionalMotion(raw.rightMethod,vehicles)
    ? randomDirectionalRevision : raw.rightMethod === 'spline-slam-range' && vehicles === 10 ? randomFormationRevision : randomWallReadoutRevision;
  return experimentSettings({...raw,echoFitRevision,pairFitRevision,wideFitRevision,randomWallReadoutRevision:wallRevision,randomPoseReadoutRevision,upperMapRevision,independentPoseRevision:poseRevision,echoPoseRevision:nearEchoRevision,fleetMotionRevision:layered?fleetRevision:undefined,routeRevision:independent?upperRouteRevision:undefined,wallLengthM:100,driveToWallEnd:true,driveFromEntrance:true,mapCalibration:wall100Revision,
    ...(isSplineSlam(canonicalRightMethod(raw.rightMethod))?{slamForwardOnly:true,slamInitialHeading:false,requireInitialV1Heading:false}:{})});
}

// Use the archived random-route model on free-drive measurements. The returned
// settings belong only to the receiver, never to scene generation or its cache.
export function slamReceiverSettings(input){
  if(input.wideFitRevision===wideFitRevision)return input;
  if(input.slamVariant!=='motion' || input.route!=='free' || !isSplineSlam(input.rightMethod))return input;
  return simulatorSettings({...input,route:'random',trajectory:undefined,slamModel:undefined});
}

// A SLAM comparison changes the physical trajectory used by both estimators.
export function experimentSettings(raw={}) {
  if(customComparison(raw))return comparisonSettings(raw);
  const predict=raw.rightMethod==='spline-slam-predict' ||
    (raw.rightMethod==='spline-slam-range' && raw.directBank===true && raw.directPredict===true);
  const bank=predict || raw.rightMethod==='spline-slam-bank' || (raw.directBank===true && raw.rightMethod==='spline-slam-range');
  const method=bank?'spline-slam-range':canonicalRightMethod(raw.rightMethod);
  // Preserve the forward-only protocol of archived drives. Free motion has no exit or heading prior.
  const input=normalizeInput({...raw,rightMethod:method,trajectory:undefined});
  if(method==='vehicle-adaptive'&&!supportsVehicleSelection(input))
    throw new RangeError('EchoSpline-Adaptive needs an upper wall and 10 vehicles.');
  if(input.route!=='free' && raw.mapCalibration===wall100Revision && [3,10].includes(input.vehicles) && (!raw.splineInitializer || raw.splineInitializer==='spatial-tangent-20261204'))input.mapCalibration=wall100Revision;
  const drive=isDriveSlam({rightMethod:method});
  const physical=!drive && isSplineSlam(method) && raw.slamVariant==null && raw.slamModel===freeSlamRevision;
  const geometry=isGeometryRevision(raw.slamModel) || (input.route==='free' && !physical);
  const variant=isSplineSlam(method)?(rightMethods[method].slamVariant??raw.slamVariant??(raw.slamModel===wallMatchingRevision?'matching':geometry?'geometry':undefined)):undefined;
  if(variant!=null){
    if(variant==='matching'&&!supportsWallMatching({...input,rightMethod:method}))throw new RangeError('Wall matching requires a recorded echo-only run with three vehicles on the free upper-wall route');
    if(!drive && !['geometry','motion','matching'].includes(variant))throw new RangeError('Unknown SLAM variant');
    input.slamVariant=variant;
  }
  if(input.apMode && (!usesAP(method,input.apMode,variant) || physical))
    throw new RangeError('APs require Geometry only. SLAM supports two entrance APs with optional 85 m + LOS.');
  const forward=isSplineSlam(method) && input.route!=='free' && (variant || physical || bank || raw.slamForwardOnly===true || raw.trajectory==='slam-general-forward');
  if(forward){
    // The simulated route is unchanged. Only the legacy estimator constrains its direction.
    if(bank && !physical && !variant){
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
  if(input.route!=='free' && !forward && method==='spline-slam-range' && (upper || raw.slamInitialHeading===true))input.slamInitialHeading=true;
  if(method!=='wmp')input.rightMethod=method;
  if(raw.upperMapRevision===upperMapRevision && input.mapCalibration===wall100Revision && input.scene==='layered' && input.wallSide==='upper' && input.sigmaP===0 && input.sigmaD===.4 && input.specular && (input.lambda0===0 || input.roughness===0) && input.fleetMotionRevision===closeFleetMotionRevision && (input.route==='straight' || input.routeRevision===upperRouteRevision))input.upperMapRevision=upperMapRevision;
  // The model is tied to a measured-range protocol, never to the speed label.
  // Recorded comparisons without this fit revision retain their original receiver.
  const wideSensors=input.freeRouteRevision===freeRouteRevision && input.route==='free' &&
    [3,10].includes(input.vehicles) && input.sigmaD===.4 && input.specular &&
    (input.lambda0===0 || input.roughness===0) && input.resolution===.6;
  const currentFit=!input.splineInitializer || input.splineInitializer===spatialInitializer;
  if(raw.echoFitRevision===echoFitRevision && wideSensors && input.sigmaP===0 && currentFit)
    input.echoFitRevision=echoFitRevision;
  if(raw.pairFitRevision===pairFitRevision && wideSensors && input.sigmaP===0 && currentFit && rightMethods[method]?.pairSelector)
    input.pairFitRevision=pairFitRevision;
  // Changing left-side spline settings must not switch the GAT checkpoint.
  if(raw.wideFitRevision===wideFitRevision && wideSensors &&
      (isSplineSlam(method) ? variant==='motion' && input.snapshots<=100 :
        input.sigmaP===0 && (method==='gat' || method==='gat-range-fit' ||
          (currentFit && !input.echoKnotM && !input.echoSupportM && (input.cnnResidualWeight??1)===1))))
    input.wideFitRevision=wideFitRevision;
  if(input.drivePastEnds && input.wideFitRevision && method==='spline-slam-range' &&
      variant==='motion' && !input.apMode && raw.directMotionRevision===directMotionRevision){
    input.directMotionRevision=directMotionRevision;
    if(echoRegistrationRevisions.includes(raw.echoRegistrationRevision))input.echoRegistrationRevision=raw.echoRegistrationRevision;
  }
  if(physical || drive || variant==='geometry' || variant==='matching'){
    input.slamModel=physical?freeSlamRevision:drive?driveSlamRevision:variant==='matching'?wallMatchingRevision:geometrySlamRevision;
    delete input.slamForwardOnly;
    delete input.slamInitialHeading;
    delete input.requireInitialV1Heading;
    return input;
  }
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
