import {isSpatialInitializer} from './echospline-spatial.mjs?v=20261204-derived';
import { normalizeInput } from './scenario.mjs?v=20261207-drive100';

import { rightMethods, canonicalRightMethod, usesUpperTrainedSlam } from './right-methods.mjs?v=20261207-upper-forward';
import { computationDevice } from './compute-device.mjs?v=20261204-echo-only-joint';

// Shared links and new UI runs use 100 m. Unversioned recorded inputs retain their original geometry.
export function simulatorSettings(raw={}) {
  return experimentSettings({...raw,wallLengthM:100,driveToWallEnd:true});
}

// A SLAM comparison changes the physical trajectory used by both estimators.
export function experimentSettings(raw={}) {
  const method=canonicalRightMethod(raw.rightMethod);
  // New runs use forward motion, including links to the retired bidirectional experiment.
  const input=normalizeInput({...raw,rightMethod:method,trajectory:undefined});
  const trajectory=raw.trajectory==='slam-upper-varied' ? 'slam-upper-forward' : (raw.trajectory??'slam-upper-forward');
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
  for(const key of ['cnnMapStride','pairMapStride',...(upper?[]:['slamMapStride'])]){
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
  if(!upper && raw.slamPoseSteps!=null){
    const steps=Number(raw.slamPoseSteps);
    if(!(Number.isInteger(steps)&&steps>=0&&steps<=4))throw new RangeError('Use zero to four SLAM position refinements');
    input.slamPoseSteps=steps;
  }
  if(!Object.hasOwn(rightMethods,method))throw new RangeError('Unknown right-hand comparison method');
  if(method==='spline-slam-range' && (upper || raw.slamInitialHeading===true))input.slamInitialHeading=true;
  if(method!=='wmp')input.rightMethod=method;
  return input;
}
