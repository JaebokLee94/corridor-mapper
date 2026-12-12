import {usesCloseFleet,closeFleetMotionRevision} from './paper-preset.mjs?v=20261209-joint-direct';
import {upperRouteRevision} from './upper-route-revision.mjs';

// Solver selection is independent of the physical data revision. Recordings
// without echoPoseRevision can still replay the original near-wall receiver.
export const nearEchoRevision = 'upper-echo-lateral-ten-20261208';
export const previousIndependentPoseRevision = 'upper-independent-range-fit-20261208';
export const temporalPoseRevision = 'upper-temporal-range-fit-20261208';
export const independentPoseRevision = 'upper-joint-direct-20261209';
export const randomPoseReadoutRevision = 'upper-random-echo-gru-20261212';
export const randomWallReadoutRevision = 'upper-random-wall-20261212';
export function randomWallReadoutFor(input) {
  return input.rightMethod === 'spline-slam-range' && input.vehicles === 10 ? 'cross-dominant' : null;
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
