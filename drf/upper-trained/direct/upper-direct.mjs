// A single surveyed pose and bearing at t=0, then echoes and current direct ranges.
// All temporal buffers are causal. Calibrated on random-motion upper-wall training
// only. Positions and the upper map are reported in the initial world frame.
import models from './selected.mjs';
import weights from './wall-weights.mjs';
import config from './direct-config.mjs';
import {createDirectReceiver} from './receiver.mjs?v=20261207-forward';
export function createRecovery(options){
  return createDirectReceiver(options,{models,weights,gain:config.gain[options.vehicles],cut:config.cut});
}
