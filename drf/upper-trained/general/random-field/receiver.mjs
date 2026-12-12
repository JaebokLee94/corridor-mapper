import {EchoSpline} from '../../../echospline.mjs?v=20261208-upper-map-speed';
import {PhysicalMap} from '../layered/physical.mjs';
import {observe} from './features.mjs';
import {createField} from './runtime.mjs';
import weights from './weights.mjs';

// Shared prefix fit of reflected ranges at the supplied vehicle positions.
export function createPoseMap() {
  return new PhysicalMap(EchoSpline,'upper');
}

// This readout is downstream of the motion filters. Refit a second wall
// with the reported poses, then correct heights on the original support.
// The optional formation update consumes this preliminary map after fitting it.
export function createRandomField(n,direct,arm,formation) {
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
      return formation ? formation(wire,report) : report;
    }
    // Refresh when a native map arrives and every fifth observation.
    let fit;
    if (curves!==previous || wire.t%5===0) {
      previous=curves;
      fit=physical.curves();
      output=field(curves,fit,rows,n,direct,arm,report);
    }
    const preliminary={...report,...output};
    return formation ? formation(wire,preliminary,fit) : preliminary;
  };
}
