// Refine the lateral coordinate immediately before the existing native map observes the current vehicle poses.
import {LateralEstimate} from './network.mjs';
import {getWeights} from './weights.mjs';

export function createFormationRefiner({mode,wallMode,vehicles,closeFleetMotionRevision}) {
  if (closeFleetMotionRevision !== true || mode !== 'spline-slam' ||
      vehicles !== 10 || !['upper','random'].includes(wallMode)) return null;

  let model, last=0;
  const pairs=vehicles*(vehicles-1)/2;
  return {
    step(wire,nativePoses) {
      if (wire.t !== last+1) throw new RangeError('Expected consecutive observations.');
      if (!model) model=new LateralEstimate(getWeights(),wire.slamKnownStarts,wallMode);
      const reflections=Array.from({length:pairs},()=>[]);
      for (const config of wire.configs) {
        const i=Math.min(config.i,config.j)-1, j=Math.max(config.i,config.j)-1;
        if (i<0 || j>=vehicles || i>=j) continue;
        const slot=i*(2*vehicles-i-1)/2+j-i-1;
        reflections[slot]=config.paths.map(path=>path.dHat);
      }
      const result=model.step(reflections,nativePoses);
      last=wire.t;
      return result;
    }
  };
}
