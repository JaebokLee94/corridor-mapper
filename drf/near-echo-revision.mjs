import {usesCloseFleet,closeFleetMotionRevision} from './paper-preset.mjs?v=20261209-joint-direct';
import {upperRouteRevision} from './upper-route-revision.mjs';

// Solver selection is independent of the physical data revision. Recordings
// without echoPoseRevision can still replay the original near-wall receiver.
export const nearEchoRevision = 'upper-echo-lateral-ten-20261208';
export const previousIndependentPoseRevision = 'upper-independent-range-fit-20261208';
export const temporalPoseRevision = 'upper-temporal-range-fit-20261208';
export const independentPoseRevision = 'upper-joint-direct-20261209';
export const usesTemporalRangeFit = revision =>
  revision === independentPoseRevision || revision === temporalPoseRevision;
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
