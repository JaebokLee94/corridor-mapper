import {usesCloseFleet,closeFleetMotionRevision} from './paper-preset.mjs?v=20261208-upper-map-speed';
import {upperRouteRevision} from './upper-route-revision.mjs';

// Solver selection is independent of the physical data revision. Recordings
// without echoPoseRevision can still replay the original near-wall receiver.
export const nearEchoRevision = 'upper-echo-lateral-ten-20261208';
export const previousIndependentPoseRevision = 'upper-independent-range-fit-20261208';
export const independentPoseRevision = 'upper-temporal-range-fit-20261208';
export const usesIndependentPoseRevision = revision =>
  revision === independentPoseRevision || revision === previousIndependentPoseRevision;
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
