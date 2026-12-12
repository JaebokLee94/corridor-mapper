import {EchoMultiplicity} from './echo-multiplicity.mjs';
import policy from './known-spline-policy.mjs?v=20261208-upper-map-speed';
import {wallConfiguration} from './map-calibration.mjs';
export {compactWall} from './compact-wall.mjs?v=20261209-shared-compute';
export function knownSplineRecipe(input,id){
  if(input.upperMapRevision!=='upper-map-speed-fit-20261208' || !Object.hasOwn(policy,id) || input.mapCalibration!=='entrance-wall100-20261207' ||
      input.scene!=='layered' || ![3,10].includes(input.vehicles) ||
      !['upper','upper-straight','upper-random'].includes(wallConfiguration(input)) || input.fleetMotionRevision!=='independent-motion-v3' ||
      input.echoKnotM!=null || input.echoSupportM!=null ||
      (id==='spline-cnn-fast' && input.cnnResidualWeight!=null && input.cnnResidualWeight!==1) ||
      (input.splineInitializer && input.splineInitializer!=='spatial-tangent-20261204'))return null;
  return policy[id];
}
// Keep both grids so a change of readout also changes the knot basis. A previously
// used grid is cached only for its own knot spacing and measured trajectory limits.
export function configureKnownSpline(spline,recipe,sigmaD){
  if(!recipe)return;
  spline.echoMultiplicity=new EchoMultiplicity(sigmaD);
  spline.referenceGrid=spline.grid;
  spline.compactGrid={...spline.grid,support:recipe.support,spacing:recipe.spacing,iterations:recipe.iterations,
    refineStride:recipe.stride,initialBending:recipe.bending,physical:recipe.physical};
  spline.grid=spline.compactGrid;
}
