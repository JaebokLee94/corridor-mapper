import {closeFleetMotionRevision} from './paper-preset.mjs';
import {upperRouteRevision} from './upper-route-revision.mjs';

// Solver selection is independent of the physical data revision. Recordings
// without echoPoseRevision can still replay the original near-wall receiver.
export const nearEchoRevision = 'upper-echo-lateral-ten-20261208';
export function supportsNearEcho(input, wallMode) {
  return input.rightMethod === 'spline-slam' && input.vehicles === 10 &&
    input.fleetMotionRevision === closeFleetMotionRevision &&
    (input.routeRevision ?? input.slamRouteModel) === upperRouteRevision &&
    (wallMode === 'upper' || wallMode === 'random');
}
