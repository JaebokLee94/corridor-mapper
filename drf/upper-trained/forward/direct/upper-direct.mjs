import m0 from './motion-512-18.mjs';
import m1 from './region-512-83.mjs';
import m2 from './rates-512-41.mjs';
import base_mixture from './base_mixture.mjs';
import base_regional from './base_regional.mjs';
import {decodeMixture} from './mixture-decode.mjs';
import {DirectFeatures as RangeRateFeatures} from './rates.mjs';
import {createDirectReceiver} from '../../direct/receiver.mjs?v=20261207-forward';

// Training and development use only forward upper-wall scenes, with the initial V1 fix
// and course, wall echoes, and direct pair ranges. Fleet-specific settings are frozen.
const settings={
  3:{models:[m0,m1,m2],weights:base_mixture,gain:1,cut:0.1,Features:RangeRateFeatures,modelWeights:[0.25, 0.25, 0.5],mapModelWeights:[0.5, 0.5, 0.0],decodeModes:decodeMixture},
  10:{models:[m0,m1],weights:base_regional,gain:1,cut:0},
};
export function createRecovery(options){
  return createDirectReceiver(options,settings[options.vehicles]);
}
