import {UPPER_VARIED_ROUTE} from './upper-varied-route.mjs';
import {UPPER_FORWARD_ROUTE,UPPER_FORWARD_LONG_ROUTE} from './upper-forward-route.mjs?v=20261207-upper100';
import {nativeInitialV1Heading,truePoses} from './scenario.mjs?v=20261207-upper100';

// Called only while assembling a freshly requested native DGX run. A legacy
// server can omit the heading measurement. Its declared route and observed V1
// start must identify the same initial condition to 0.1 micrometres in world xy.
// Reads only the first observed position and the simulator's declared physical route.
export function liveDgxInitialHeading(input,geometry,firstPose,measured) {
  if (measured!==undefined) {
    if (Number.isFinite(measured) && Math.abs(measured)<=Math.PI) return measured;
    throw new Error('Invalid V1 heading in live DGX response');
  }
  const model=geometry?.wallModel, fixedScene=input.scene==='reference'||input.scene==='random';
  if (!['slam-curved',UPPER_VARIED_ROUTE,UPPER_FORWARD_ROUTE,UPPER_FORWARD_LONG_ROUTE].includes(input.trajectory) || geometry?.wallGeneration?.trajectory!==input.trajectory
    || !geometry.spans?.length || !Array.isArray(geometry.domain) || geometry.domain.length!==4
    || !geometry.domain.every(Number.isFinite) || !Array.isArray(firstPose) || firstPose.length!==2
    || !firstPose.every(Number.isFinite) || (fixedScene ? model!==null : !(model?.L>0 && model.seed===input.seed))
    || (input.scene==='paper-upper' && !Array.isArray(model?.starts?.[0])) || (input.scene==='layered' && model?.starts))
    throw new Error('Live DGX response lacks native initial route geometry');
  const [x,y]=truePoses(1,1,model,input.trajectory)[0];
  if (!(Math.hypot(firstPose[0]-x,firstPose[1]-y)<=1e-7))
    throw new Error('Live DGX V1 initial position disagrees with the declared native route');
  const angle=nativeInitialV1Heading(model,x,input.trajectory);
  if (!Number.isFinite(angle)) throw new Error('Invalid native DGX initial tangent');
  return angle;
}
