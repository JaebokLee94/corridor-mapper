import {usesDrive} from './drive-sensors.mjs';

// Fixed production settings. Experiment overrides are recorded in the exported protocol.
export const echoFamilyDefaults=Object.freeze({
  cnnMapStride:4,cnnResidualWeight:.5,
  pairMapStride:4,pairWarmupFrames:15,
  slamMapStride:8,slamPoseSteps:2,
});
export const rightMethods={
  gat:{name:'GAT + GPR',curves:true,description:'EchoMap’s independent implementation adapts the approach of Jung et al. (ICASSP 2026). Graph attention estimates reflection points from echo tracks. Gaussian process regression fits the wall.'},
  'gat-range-fit':{name:'GAT + GPR (Range Fit)',curves:true,description:'This EchoMap extension refines GAT reflection points using four measured echo lengths and a local tangent line before fitting the wall with Gaussian process regression.'},
  wmp:{name:'WM-P',description:'Wall Mapping with Pair Tracking'},
  'spline-cnn':{name:'EchoSpline-CNN (legacy)',curves:true,deprecated:true,description:'This earlier model used range features. EchoMap retains it only to identify saved results.'},
  'spline-cnn-fast':{name:'EchoSpline-CNN',curves:true,description:'A CNN maps the wall from candidate reflection points and wall heights. In the full model, a learned correction accounts for differences between the spatial fit and the CNN prediction.'},
  'pair-ridge':{deprecated:true,name:'EchoSpline-Ridge (Computational Reduction)',curves:true,pairSelector:'ridge',description:'Ridge selects up to 10 measured pairs every 10 snapshots; EchoSpline fits a wall from the selected pairs. Frozen pair-selection model trained on 3, 5, 7 and 10 vehicles.'},
  'pair-gbdt':{deprecated:true,name:'EchoSpline-GBDT (Computational Reduction)',curves:true,pairSelector:'gbdt',description:'GBDT selects up to 10 measured pairs every 10 snapshots; EchoSpline fits a wall from the selected pairs. Frozen pair-selection model trained on 3, 5, 7 and 10 vehicles.'},
  'vehicle-adaptive':{name:'EchoSpline-Adaptive (5 of 10 vehicles)',curves:true,description:'Before ranging, pick five of ten vehicles using their reported positions and previous returns. Only their ten links enter EchoSpline.'},
  'pair-extra-trees':{name:'EchoSpline-ExtraTrees (Computational Reduction)',curves:true,pairSelector:'extraTrees',description:'ExtraTrees selects up to 10 measured pairs every 10 snapshots; EchoSpline fits a wall from the selected pairs. Frozen pair-selection model trained on 3, 5, 7 and 10 vehicles.'},
  'spline-slam':{name:'EchoSpline-SLAM (No Direct Ranges)',deprecated:true,curves:true,description:'Receives each vehicle’s surveyed start once. Causal range models estimate forward motion from pair-labelled echoes. EchoSpline fits the wall on the estimated tracks.'},
  'spline-slam-range':{name:'SLAM',curves:true,description:'Receives V1’s surveyed start, echoes and direct inter-vehicle distances. New estimates advance to the right without a heading sensor. Inter-vehicle distances constrain the vehicle formation. A trained prior supplies its world orientation and handedness, which remain ambiguous from ranges alone.'},
  'drive-slam':{name:'SLAM (Drive)',curves:true,slamVariant:'drive',description:'Uses V1’s start, measured speed and yaw rate, a first-motion heading, direct distances and echoes without APs.'},
  'drive-slam-survey':{name:'SLAM (Drive + survey)',curves:true,slamVariant:'drive-survey',description:'Adds one noisy survey of the other vehicles’ starting positions to SLAM (Drive).'},
  // Retain EchoArc for shared URLs and saved runs; it is hidden from the menu.
  arc:{name:'EchoArc-CNN',curves:true,description:'Upper-arc ellipse votes and a frozen CNN. Peak probability threshold 0.70.'}
};

export const slamAlgorithmRevision='cooperative-echo-gaps-20261207';
export const upperTrainedRevision='upper-varied-20261207';
export const generalForwardRevision='entrance-forward-20261207';
export const upperForwardRevision='upper-forward-20261207';
export const activeRightMethods=Object.keys(rightMethods).filter(id=>!rightMethods[id].deprecated);

export function supportsVehicleSelection(input){
  return Number(input.vehicles)===10 && (input.scene??'layered')==='layered' &&
    (input.wallSide==='upper'||/^upper(?:-|$)/.test(input.wallConfiguration??''));
}

export const isGatMethod = id => id === 'gat' || id === 'gat-range-fit';

const isRangeSlam=id=>id==='spline-slam' || id==='spline-slam-range';
export function isSplineSlam(id) {
  return isRangeSlam(id) || usesDrive(id);
}

export const geometrySlamRevision='geometry-pairs-spans-20261214';
export const driveSlamRevision='drive-sensors-spans-20261214';
export const isGeometryRevision=id=>id===geometrySlamRevision || id==='geometry-pairs-20261213';
export const isDriveSlam=input=>usesDrive(input.rightMethod);
export const wallMatchingRevision='wall-matching-20261213';
export const supportsWallMatching=input=>input.rightMethod==='spline-slam' && Number(input.vehicles)===3 &&
  input.wallSide==='upper' && input.route==='free';
export const usesWallMatching=input=>input.slamVariant==='matching' ||
  (input.slamVariant==null && input.slamModel===wallMatchingRevision);
export const isGeometrySlam=input=>isRangeSlam(input.rightMethod) &&
  (usesWallMatching(input) || input.slamVariant==='geometry' || (input.slamVariant==null && isGeometryRevision(input.slamModel)));
export const slamVariantName=(id,variant='geometry',ap='')=>
  usesDrive(id) ? rightMethods[id].name :
  id==='spline-slam-range'
    ? (variant==='motion'?'SLAM (Motion prior)':`SLAM (Geometry only${ap?' + '+ap:''})`)
    :
    `EchoSpline-SLAM (No Direct · ${variant==='motion'?'Motion prior':variant==='matching'?'Wall matching':'Geometry only'})`;

// Only a recorded revision selects the retired physical receiver.
export const freeSlamRevision='free-range-20261213';
export const isFreeSlam=input=>isRangeSlam(input.rightMethod) && input.slamVariant==null && input.slamModel===freeSlamRevision;
export const freeSlamName=id=>id==='spline-slam-range'
  ? 'EchoSpline-SLAM (Direct · no training)' : 'EchoSpline-SLAM (No Direct · no training)';

// The range-only worker receives a model ID; route generation stays outside the receiver.
export function upperSlamRevision(input) {
  if (!isRangeSlam(input.rightMethod) || ![3,10].includes(input.vehicles) ||
      !Number.isInteger(input.snapshots) || input.snapshots<1 || input.snapshots>100) return null;
  if ([generalForwardRevision,upperForwardRevision,upperTrainedRevision].includes(input.slamModel)) return input.slamModel;
  if (input.scene!=='paper-upper') return null;
  if (input.trajectory==='slam-general-forward') return generalForwardRevision;
  if (input.trajectory==='slam-upper-forward') return upperForwardRevision;
  if (input.trajectory==='slam-upper-varied') return upperTrainedRevision;
  return null;
}
export const usesUpperTrainedSlam = input => upperSlamRevision(input)!==null;

// Expose the declared wall topology to the receiver. No seed, dimensions or
// simulated positions are needed to select the layered range model.
export function layeredSlamMode(input) {
  if (!isRangeSlam(input.rightMethod) || !input.slamForwardOnly || ![3,10].includes(input.vehicles) ||
      !Number.isInteger(input.snapshots) || input.snapshots<1 || input.snapshots>100) return null;
  if (['upper','lower','both','straight','random'].includes(input.layeredSlamMode)) return input.layeredSlamMode;
  if (input.scene!=='layered') return null;
  if (input.trajectory==='slam-layered-random') return 'random';
  if (input.trajectory==='slam-layered-straight') return 'straight';
  if (input.trajectory==='slam-layered-forward' && ['upper','lower','both'].includes(input.wallSide)) return input.wallSide;
  return null;
}

export function isDirectPredictRecord(protocol){
  return ['direct-predict-20261210','direct-predict-lane-1','direct-predict-echo-motion-2','direct-predict-proposal-robust-4','direct-predict-measurement-history-5','direct-predict-facet-dwell-6'].includes(protocol?.revision);
}

// The same executable ID also appears in saved runs with older position sensors.
export function recordedMethodName(protocol){
  if(usesDrive(protocol?.id))return rightMethods[protocol.id].name;
  if(isSplineSlam(protocol?.id) && (protocol.slamVariant || isGeometryRevision(protocol.revision)))
    return protocol.name?.replace('SLAM (Geometry only · ', 'SLAM (Geometry only + ') ?? slamVariantName(protocol.id,protocol.slamVariant);
  if(protocol?.revision===freeSlamRevision)return protocol.name;
  if(protocol?.revision==='direct-bank-c-20261209' || isDirectPredictRecord(protocol))return protocol.name;
  if(protocol?.id==='spline-slam-range' && protocol.parameters?.knownInitialHeading)
    return 'EchoSpline-SLAM (Direct Ranges + V1 Initial Heading)';
  if(protocol?.id==='spline-slam' && protocol.parameters?.poseInputs!=='starts-and-echoes'){
    return protocol.parameters?.knownStartVehicles==='all'
      ? 'EchoSpline-SLAM (Recorded Odometry)' : 'EchoSpline-SLAM (Recorded V1 + Odometry)';
  }
  if(protocol?.id==='spline-slam-range' && protocol.parameters?.poseInputs!=='anchor-echoes-and-direct-ranges')
    return 'EchoSpline-SLAM (Recorded V1 + Odometry + Direct Ranges)';
  return rightMethods[protocol?.id]?.name ?? protocol?.name;
}

// Migrate new execution requests only; saved result IDs retain their original meaning.
export function canonicalRightMethod(id){
  return id==='spline-cnn'?'spline-cnn-fast':(id==='wmf'||id==='gbdt')?'wmp':id??'wmp';
}
