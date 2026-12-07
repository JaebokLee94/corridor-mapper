// Public scenario settings used in the upper-wall WM-P calibration.
export const PAPER_DOMAIN = Object.freeze([0, 100, -20, 50]);
export const PAPER_SETTINGS = Object.freeze({scene:'paper-upper', wallSide:'upper', snapshots:100,
  sigmaP:0, sigmaD:0.4, specular:true, roughness:0, lambda0:0, resolution:0.6});
// A cubic ramp keeps the initial and final tangents of a 100-snapshot drive.
export function wallEndProgress(time) {
  const u=Math.min(1,Math.max(0,time/99));
  return u*u*(3-2*u);
}
// Older physical servers may silently ignore a new scene parameter.
export const matchesPhysicalSettings = (input,geometry) =>
  (!input.driveToWallEnd || geometry?.wallModel?.driveToWallEnd===true) &&
  (!input.driveFromEntrance || geometry?.wallModel?.driveFromEntrance===true) &&
  (!input.routeRevision || geometry?.wallModel?.routeRevision===input.routeRevision) &&
  (input.wallLengthM==null || (geometry?.wallModel?.L===input.wallLengthM && geometry.domain?.[0]===0 && geometry.domain[1]===input.wallLengthM));
export const candidateDomain = scene => scene === PAPER_SETTINGS.scene ? PAPER_DOMAIN : undefined;
