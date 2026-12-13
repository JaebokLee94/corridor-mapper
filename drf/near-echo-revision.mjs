import {usesCloseFleet,closeFleetMotionRevision} from './paper-preset.mjs?v=20261214-ap-visibility';
import {upperRouteRevision} from './upper-route-revision.mjs';

// Solver selection is independent of the physical data revision. Recordings
// without echoPoseRevision can still replay the original near-wall receiver.
export const nearEchoRevision = 'upper-echo-lateral-ten-20261208';
export const previousIndependentPoseRevision = 'upper-independent-range-fit-20261208';
export const temporalPoseRevision = 'upper-temporal-range-fit-20261208';
export const independentPoseRevision = 'upper-joint-direct-20261209';
export const randomPoseReadoutRevision = 'upper-random-echo-gru-20261212';
const crossRevision = 'upper-random-wall-20261212';
export const randomWallReadoutRevision = 'upper-random-field-20261212';
export const randomFormationRevision = 'upper-random-formation-20261212';
export const randomDirectionalRevision = 'upper-random-directional-20261212';
export const randomJointCovRevision = 'upper-random-jointcov-20261213';
export const randomSignalsRevision = 'upper-random-signals-20261213';
export function signalWallArm(rightMethod,vehicles) {
  if (rightMethod === 'spline-slam' && vehicles === 3) return 'plus';
  return null;
}
export const randomOmitRevision = 'upper-random-omit-20261213';
export function supportsOmitMotion(rightMethod,vehicles) {
  return (rightMethod === 'spline-slam-range' && vehicles === 3) ||
    (rightMethod === 'spline-slam' && vehicles === 10) ||
    (rightMethod === 'spline-slam-range' && vehicles === 10);
}
export const randomDriftRevision = 'upper-random-drift-20261212';
export function supportsDriftMotion(rightMethod,vehicles) {
  return (rightMethod === 'spline-slam' && vehicles === 3) ||
    (rightMethod === 'spline-slam-range' && vehicles === 10);
}
// Restricted to cells that improved held-out full-wall F1.
export function supportsDirectionalMotion(rightMethod, vehicles) {
  return (rightMethod === 'spline-slam-range' && vehicles === 3) ||
    (rightMethod === 'spline-slam' && vehicles === 10);
}
export function randomWallReadoutFor(input,revision=input.randomWallReadoutRevision) {
  const direct = input.rightMethod === 'spline-slam-range';
  if (revision === randomJointCovRevision)
    return input.rightMethod === 'spline-slam' && input.vehicles === 10 &&
      input.randomPoseReadoutRevision === randomPoseReadoutRevision ? 'field-jointcov' : null;
  if (revision === randomSignalsRevision) {
    if (!direct && input.vehicles === 10 && input.randomPoseReadoutRevision !== randomPoseReadoutRevision) return null;
    return signalWallArm(input.rightMethod,input.vehicles) ? 'field-signals' : null;
  }
  if (revision === randomOmitRevision) {
    if (!direct && input.vehicles === 10 && input.randomPoseReadoutRevision !== randomPoseReadoutRevision) return null;
    return supportsOmitMotion(input.rightMethod,input.vehicles) ? 'field-omit' : null;
  }
  if (revision === randomDriftRevision) {
    if (!direct && input.vehicles === 10 && input.randomPoseReadoutRevision !== randomPoseReadoutRevision) return null;
    return supportsDriftMotion(input.rightMethod,input.vehicles) ? 'field-drift' : null;
  }
  if (revision === randomDirectionalRevision) {
    if (!direct && input.vehicles === 10 && input.randomPoseReadoutRevision !== randomPoseReadoutRevision) return null;
    return supportsDirectionalMotion(input.rightMethod,input.vehicles) ? 'field-directional' : null;
  }
  if (revision === randomFormationRevision) return direct && input.vehicles === 10 ? 'field-formation' : null;
  if (revision === crossRevision) return direct && input.vehicles === 10 ? 'cross-dominant' : null;
  if (revision !== randomWallReadoutRevision || ![3,10].includes(input.vehicles)) return null;
  if (direct) return input.vehicles === 10 ? 'field-full' : 'field-bounded';
  // The ten-vehicle echo model was fitted on GRU-corrected positions.
  if (input.rightMethod !== 'spline-slam' ||
      (input.vehicles === 10 && input.randomPoseReadoutRevision !== randomPoseReadoutRevision)) return null;
  return 'field-adaptive';
}
export const denseEchoPoseRevision = 'upper-dense-echo-20261212';
// These operating conditions showed repeatable loss on multi-return packets.
export function denseEchoRecovery(vehicles, wallMode, sigmaD) {
  if (sigmaD !== 0.4 || wallMode !== 'straight') return null;
  if (vehicles === 3) return 'physical-wall';
  if (vehicles === 10) return 'independent-pose-wall';
  return null;
}
export const usesTemporalRangeFit = revision =>
  revision === independentPoseRevision || revision === temporalPoseRevision || revision === denseEchoPoseRevision;
export const usesIndependentPoseRevision = revision =>
  usesTemporalRangeFit(revision) || revision === previousIndependentPoseRevision;
export function supportsIndependentPose(input, wallMode) {
  return input.fleetMotionRevision === closeFleetMotionRevision && [3,10].includes(input.vehicles) &&
    (input.rightMethod === 'spline-slam' || input.rightMethod === 'spline-slam-range') &&
    (wallMode === 'straight' || ((wallMode === 'upper' || wallMode === 'random') &&
      (input.routeRevision ?? input.slamRouteModel) === upperRouteRevision));
}

export function supportsNearEcho(input, wallMode) {
  return input.rightMethod === 'spline-slam' && input.vehicles === 10 &&
    usesCloseFleet(input.fleetMotionRevision) &&
    (input.routeRevision ?? input.slamRouteModel) === upperRouteRevision &&
    (wallMode === 'upper' || wallMode === 'random');
}
