import {wallConfiguration} from '../map-calibration.mjs';
const policies={"pair-ridge":{"arm":"regular","spacing":3.5,"reach":4.0,"kind":"evidence","gain":1,"merge":0},"pair-gbdt":{"arm":"all","spacing":3.5,"reach":2.5,"kind":"shape","gain":1,"merge":0},"pair-extra-trees":{"arm":"dense","spacing":3.5,"reach":2.5,"kind":"evidence","gain":1,"merge":0}};
export function upperPairRecipe(input,id){
  if(input.upperMapRevision!=='upper-map-speed-fit-20261208' || !Object.hasOwn(policies,id) || !policies[id] ||
      input.scene!=='layered' || input.mapCalibration!=='entrance-wall100-20261207' || input.fleetMotionRevision!=='independent-motion-v3' ||
      ![3,10].includes(input.vehicles) || !['upper','upper-straight','upper-random'].includes(wallConfiguration(input)) ||
      (input.splineInitializer!=null && input.splineInitializer!=='spatial-tangent-20261204'))return null;
  return {...policies[id],sigmaD:input.sigmaD,echoKnotM:input.echoKnotM,echoSupportM:input.echoSupportM};
}
