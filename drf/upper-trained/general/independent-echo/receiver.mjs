// No Direct SLAM for independent upper-wall curves. All models see only the
// initial survey, current/prior identified reflected lengths and elapsed ticks.
import {EchoFeatures} from '../spaced-echo/formation/features.mjs';
import {PhysicalMap} from '../layered/physical.mjs';
import {observations} from '../layered/vehicle.mjs';
import {UpperEnvelope} from '../spaced-echo/envelope-wall.mjs';
import envelopeWeights from '../spaced-echo/wall-weights.mjs';
import {EchoSpline} from '../../../echospline.mjs?v=20261208-upper-map-speed';
import {CausalEchoObserver} from './observer.mjs';
import {PoseWall, readReflections, mixPoses} from './fusion.mjs';
import * as gru from './gru-weights.mjs';
import * as tcn from './tcn-weights.mjs';
const enabled = new Set(["upper:3", "upper:10", "random:3", "random:10", "straight:3", "straight:10"]);
const models = [gru, tcn];

export function supportsIndependentEcho(vehicles, wallMode) {
  return enabled.has(wallMode + ':' + vehicles);
}

// Wrap the native measurement receiver before the shared SLAM continuity readout.
// The fallback must have the same survey and range-only sensor contract.
export function refineIndependentEcho(native, {vehicles, wallMode, finalT=100, buildWall=true}) {
  if (!supportsIndependentEcho(vehicles, wallMode)) return native;
  const wall = buildWall ? new PoseWall(wallMode, finalT, {PhysicalMap, EchoSpline, UpperEnvelope, envelopeWeights}) : null;
  let extract, observers;
  return {step(wire) {
    const prior = native.step(wire);
    if (wire.t === 1) {
      extract = new EchoFeatures(wire.slamKnownStarts);
      observers = models.map(m => new CausalEchoObserver(m.getWeights(), m.kind, wire.slamKnownStarts));
    }
    const features = extract.step(readReflections(wire, vehicles));
    const estimates = observers.map(observer => observer.step(features));
    const learned = mixPoses(estimates[0], estimates[1], .5, .5);
    const estimatedPoses = mixPoses(prior.estimatedPoses, learned, 1, 0.5);
    if (!wall) return {...prior, estimatedPoses};
    const edges = observations(wire, vehicles, false);
    return {...prior, estimatedPoses, curves:wall.step(wire, estimatedPoses, edges)};
  }};
}
