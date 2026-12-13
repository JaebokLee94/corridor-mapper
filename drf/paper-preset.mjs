// Public scenario settings used in the upper-wall WM-P calibration.
export const PAPER_DOMAIN = Object.freeze([0, 100, -20, 50]);
export const PAPER_SETTINGS = Object.freeze({scene:'paper-upper', wallSide:'upper', snapshots:100,
  sigmaP:0, sigmaD:0.4, specular:true, roughness:0, lambda0:0, resolution:0.6});
// A cubic ramp keeps the initial and final tangents of a 100-snapshot drive.
export function wallEndProgress(time) {
  const u=Math.min(1,Math.max(0,time/99));
  return u*u*(3-2*u);
}
// Opt in on new simulator runs. Archived physical settings keep their original fleet.
export const freeRouteRevision='wide-bends-v1';
export const fleetMotionRevision='spaced-curves-v1';
export const previousCloseFleetRevision='near-wall-curves-v2';
export const closeFleetMotionRevision='independent-motion-v3';
export const usesCloseFleet=revision=>revision===closeFleetMotionRevision || revision===previousCloseFleetRevision;
export const usesSpacedFleet=revision=>revision===fleetMotionRevision || usesCloseFleet(revision);
// Older physical servers may silently ignore a new scene parameter.
export const matchesPhysicalSettings = (input,geometry) =>
  (input.route!=='free' || geometry?.wallModel?.route==='free') &&
  (input.freeRouteRevision===geometry?.wallModel?.freeRouteRevision) &&
  (input.apMode==='mobile' ? geometry?.wallModel?.apMode==='mobile' && geometry.wallModel.vehicles===input.vehicles
    : geometry?.wallModel?.apMode!=='mobile') &&
  (!input.driveToWallEnd || geometry?.wallModel?.driveToWallEnd===true) &&
  (!input.driveFromEntrance || geometry?.wallModel?.driveFromEntrance===true) &&
  (!input.fleetMotionRevision || geometry?.wallModel?.fleetMotionRevision===input.fleetMotionRevision) &&
  (!input.routeRevision || geometry?.wallModel?.routeRevision===input.routeRevision) &&
  ((input.speedProfile??'native')===(geometry?.wallModel?.speedProfile??'native')) &&
  (input.wallLengthM==null || (geometry?.wallModel?.L===input.wallLengthM && geometry.domain?.[0]===0 && geometry.domain[1]===input.wallLengthM));
export const candidateDomain = scene => scene === PAPER_SETTINGS.scene ? PAPER_DOMAIN : undefined;
