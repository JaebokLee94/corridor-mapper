import {EchoFeatures} from '../spaced-echo/formation/features.mjs';

// Delta blend preserves the surveyed initial positions and forward travel. Blending
// coefficients are fixed on validation data, independent of the observed speed.
export function mixPoses(old, candidate, xWeight, yWeight) {
  return old.map(([x, y], i) => [
    x + xWeight * (candidate[i][0] - x), y + yWeight * (candidate[i][1] - y)
  ]);
}

// Convert unordered identified (i,j) pairs to canonical i<j row order.
// Absence of an edge yields an empty list, never an invented echo.
export function readReflections(wire, vehicles) {
  const reflections = Array.from({length:vehicles * (vehicles - 1) / 2}, () => []);
  for (const {i, j, paths} of wire.configs) {
    const a = Math.min(i, j) - 1, b = Math.max(i, j) - 1;
    if (a < 0 || b >= vehicles || a >= b) continue;
    const slot = a * (2 * vehicles - a - 1) / 2 + b - a - 1;
    reflections[slot] = paths.map(p => p.dHat);
  }
  return reflections;
}

// One reader per receiver run. Models share the current features, but keep their own hidden state.
export function createEchoFrameReader(vehicles) {
  let extractor, lastWire, frame;
  return wire => {
    if (wire !== lastWire) {
      if (wire.t === 1) extractor = new EchoFeatures(wire.slamKnownStarts);
      frame = extractor.step(readReflections(wire, vehicles));
      lastWire = wire;
    }
    return frame;
  };
}

// Physical echo map observes the corrected foci before producing any wall geometry.
export class PoseWall {
  constructor(route, finalT, {PhysicalMap, EchoSpline, UpperEnvelope, envelopeWeights}) {
    this.finalT=finalT;
    this.map=new PhysicalMap(EchoSpline, route === 'straight' ? 'straight' : 'upper');
    this.envelope=route === 'random' ? new UpperEnvelope(envelopeWeights) : null;
    this.heard=false;
    this.curves=[];
  }
  step(wire, poses, edges, report = true) {
    this.map.observe(poses,wire);
    this.envelope?.observe(poses,edges);
    this.heard ||= wire.configs.some(c=>c.paths.some(z=>z.dHat>0));
    const t=wire.t;
    if(report && this.heard && (t===1 || t===5 || t===this.finalT || t>5 && (t-5)%8===0)) {
      const curves=this.map.curves();
      this.curves=this.envelope ? this.envelope.correct(curves) : curves;
    }
    return this.curves;
  }
}
