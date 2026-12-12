import {EchoSpline} from '../../../echospline.mjs?v=20261208-upper-map-speed';
import {PhysicalMap} from '../layered/physical.mjs';
import {observe} from './features.mjs';
import {createField} from './runtime.mjs';
import weights from './weights.mjs';

// For externally fixed foci, observe the N x 2 positions and the current
// reflected ranges, then read curves() directly. No pose-error correction.
// The range-only receiver below uses this same fit as a second estimate.
export function createPoseMap() {
  return new PhysicalMap(EchoSpline,'upper');
}

// This readout is downstream of the motion filters. Refit a second wall
// with the reported poses, then correct heights on the original support.
// One history per run. The corrected map never re-enters a pose estimator.
export function createRandomField(n,direct,arm) {
  const physical=createPoseMap(), rows=[], field=createField(weights);
  let previous, output, incomplete=false, heard=false;
  return (wire, report) => {
    const {estimatedPoses:poses,curves}=report;
    incomplete ||= poses.length!==n || poses.some(p=>!p?.every(Number.isFinite));
    if (incomplete) return report;
    physical.observe(poses,wire);
    rows.push(observe(poses,wire.configs));
    heard ||= rows.at(-1).edges.length>0;
    if (!heard || !curves.length) {
      previous=undefined;
      return report;
    }
    // Refresh when a native map arrives and every fifth observation.
    if (curves!==previous || wire.t%5===0) {
      previous=curves;
      output=field(curves,physical.curves(),rows,n,direct,arm,report);
    }
    return {...report,...output};
  };
}
