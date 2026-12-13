import {echoFitRevision} from './echospline-spatial.mjs?v=20261213-consensus';
import {EchoMultiplicity} from './echo-multiplicity.mjs';
import policy from './known-spline-policy.mjs?v=20261208-upper-map-speed';
import {wallConfiguration} from './map-calibration.mjs';
export {compactWall} from './compact-wall.mjs?v=20261209-shared-compute';
export function knownSplineRecipe(input,id){
  // One set of physical parameters across both fleet sizes and speed profiles.
  if(id==='echoSpline' && input.echoFitRevision===echoFitRevision)
    return {spacing:input.echoKnotM??2,support:input.echoSupportM??2,bending:2,iterations:10,stride:1,consensusRadius:8};
  if(input.upperMapRevision!=='upper-map-speed-fit-20261208' || !Object.hasOwn(policy,id) || input.mapCalibration!=='entrance-wall100-20261207' ||
      input.scene!=='layered' || ![3,10].includes(input.vehicles) ||
      !['upper','upper-straight','upper-random'].includes(wallConfiguration(input)) || input.fleetMotionRevision!=='independent-motion-v3' ||
      input.echoKnotM!=null || input.echoSupportM!=null ||
      (id==='spline-cnn-fast' && input.cnnResidualWeight!=null && input.cnnResidualWeight!==1) ||
      (input.splineInitializer && input.splineInitializer!=='spatial-tangent-20261204'))return null;
  return policy[id];
}
export function configureKnownSpline(spline,recipe,sigmaD){
  if(!recipe)return;
  const grid={...spline.grid,support:recipe.support,spacing:recipe.spacing,iterations:recipe.iterations,
    refineStride:recipe.stride,initialBending:recipe.bending,physical:recipe.physical};
  if(recipe.consensusRadius){
    spline.side='upper';
    spline.consensusRadius=recipe.consensusRadius;
  }
  if(recipe.head){
    // Only Rugged Wall Recovery switches knot bases when measured echoes separate.
    spline.echoMultiplicity=new EchoMultiplicity(sigmaD);
    spline.referenceGrid=spline.grid;
    spline.compactGrid=grid;
  }else{
    spline.fixedSupport=recipe.support;
  }
  spline.grid=grid;
}
