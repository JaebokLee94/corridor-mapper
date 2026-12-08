// Refine the lateral coordinate immediately before the existing native map observes the current vehicle poses.
import {LateralEstimate} from './network.mjs?v=20261209-shared-compute';
import {createEchoFrameReader} from '../../independent-echo/fusion.mjs?v=20261209-shared-compute';
import {getWeights} from './weights.mjs';

export function createFormationRefiner({mode,wallMode,vehicles,closeFleetMotionRevision,echoFrame=createEchoFrameReader(vehicles)}) {
  if (closeFleetMotionRevision !== true || mode !== 'spline-slam' ||
      vehicles !== 10 || !['upper','random'].includes(wallMode)) return null;

  let model, last=0;
  return {
    step(wire,nativePoses) {
      if (wire.t !== last+1) throw new RangeError('Expected consecutive observations.');
      if (!model) model=new LateralEstimate(getWeights(),wire.slamKnownStarts,wallMode);
      const result=model.stepFeatures(echoFrame(wire),nativePoses);
      last=wire.t;
      return result;
    }
  };
}
