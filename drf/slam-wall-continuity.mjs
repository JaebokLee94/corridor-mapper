// SLAM wall polylines and all distances are in world metres. Use a metre of
// supported wall on each end to estimate tangents on dense or coarse grids.
const maxGapM = 5, tangentWindowM = 1, maxAngle = 35 * Math.PI / 180, maxNormalErrorM = .4;

function endpointSlope(line, atStart) {
  const start = atStart ? 0 : line.length - 1, direction = atStart ? 1 : -1;
  const p = line[start];
  let i = start + direction;
  while (i > 0 && i < line.length - 1 && Math.abs(line[i][0] - p[0]) < tangentWindowM) i += direction;
  return (line[i][1] - p[1]) / (line[i][0] - p[0]);
}

function canBridge(left, right, rangeSupported=false) {
  const a = left.at(-1), b = right[0], dx = b[0] - a[0], dy = b[1] - a[1];
  // Interior returns can split one gap into two short spans at most.
  if (dx <= 0 || Math.hypot(dx, dy) > (rangeSupported ? 2 : 1)*maxGapM ||
      dx > a[0] - left[0][0] || dx > right.at(-1)[0] - b[0]) return false;
  const s = endpointSlope(left, false), t = endpointSlope(right, true), angle = Math.atan2(dy, dx);
  // A parallel but offset fragment can pass the angle tests. Test the actual
  // displacement against the mean endpoint tangent, measured along its normal.
  const mean = (s + t) / 2;
  return Math.abs(angle - Math.atan(s)) <= maxAngle && Math.abs(angle - Math.atan(t)) <= maxAngle &&
    (rangeSupported || Math.abs(dy - mean * dx) / Math.hypot(1, mean) <= maxNormalErrorM);
}

// The tangent initializer can miss contacts that the final range fit recovers.
// Scan ordered gaps once. Require two distinct observation rows within 2σ and
// overlapping support intervals from end to end for a range-backed connection.
// Input: one upper fit, x/heights [G] and M range matches (m). O(G + M log M)
// time and O(G + M) space. Never extend the first or last supported point.
function splineSpans({x,heights,matches,support},sigmaD) {
  const hits=matches.filter(p=>Math.abs(p.e)<=2*sigmaD).sort((a,b)=>a.x-b.x);
  let j=0, k=0;
  return (left,right)=>{
    const a=left.at(-1),b=right[0],angle=Math.atan2(b[1]-a[1],b[0]-a[0]);
    while(k<hits.length && hits[k].x<=a[0])k++;
    let last=a[0],covered=true;
    const rows=new Set();
    while(k<hits.length && hits[k].x<b[0]){
      const hit=hits[k++];
      if(hit.x-last>2*support)covered=false;
      rows.add(hit.observationIndex);
      last=hit.x;
    }
    const confirmed=covered && b[0]-last<=2*support && rows.size>=2;
    if(!canBridge(left,right,confirmed))return null;
    while(j<x.length && x[j]<=a[0])j++;
    const span=[a];
    while(j<x.length && x[j]<b[0]){
      span.push([x[j],heights[j]]);
      j++;
    }
    span.push(b);
    // Reject a fold or excursion hidden between compatible endpoint tangents.
    for(let i=1;i<span.length;i++){
      const [u,v]=span[i-1],[s,t]=span[i];
      if(!Number.isFinite(t) || Math.abs(Math.atan2(t-v,s-u)-angle)>maxAngle)return null;
    }
    return span;
  };
}

// Only upper consensus fits have a single trusted side and fixed contact reach.
// Expose the original runs to pose tracking, and discard the fit workspace.
export function estimateSlamWall(spline,sigmaD) {
  const upper=spline.side==='upper' && spline.consensusRadius;
  const {curves,ambiguous,fit}=spline.estimate(upper?'compact':false);
  if(upper && fit && curves.length>1){
    const wall=connectShortWallGaps(curves,'upper',splineSpans(fit,sigmaD));
    if(wall.interpolatedCurves.length)return {wall,ambiguous};
  }
  return {wall:{curves},ambiguous};
}

function straightSpan(left,right) {
  return canBridge(left,right) ? [left.at(-1),right[0]] : null;
}

/** Boundary-preserving readout of ordered SLAM fragments [fragment][point][x,y].
 * Each side is emitted as increasing, nonoverlapping x runs. Both-wall mapping
 * concatenates the independent sides. Only an x reset identifies that boundary
 * without extra labels. An ambiguous order or a sparse isolated tip stays open.
 * O(vertices) time and O(vertices) output in the worst case. No truth or state.
 */
export function connectShortWallGaps(curves, wallSide = 'upper', bridge=straightSpan) {
  const interpolatedCurves = [], original = {curves, supportedCurves: curves, interpolatedCurves};
  if (curves.length < 2) return original;
  const resets = [];
  for (let i = 0; i < curves.length; i++) {
    const line = curves[i];
    if (line.length < 2 || line.some(([x, y], j) =>
      !Number.isFinite(x) || !Number.isFinite(y) || (j && x <= line[j-1][0]))) return original;
    if (i && line[0][0] <= curves[i-1].at(-1)[0]) resets.push(i);
  }
  if (wallSide === 'both' ? resets.length !== 1 : resets.length !== 0) return original;
  const joined = [curves[0]];
  for (let i = 1; i < curves.length; i++) {
    const left = curves[i-1], right = curves[i];
    const span=i===resets[0] ? null : bridge(left,right);
    if (!span) {
      joined.push(right);
      continue;
    }
    interpolatedCurves.push(span);
    // Copy a supported run only once, and keep its original vertex coordinates.
    if (joined.at(-1) === left) joined[joined.length-1] = left.slice();
    for(let j=1;j<span.length-1;j++)joined.at(-1).push(span[j]);
    for (const p of right) joined.at(-1).push(p);
  }
  return interpolatedCurves.length ? {curves: joined, supportedCurves: curves, interpolatedCurves} : original;
}

// Both playback and the final-only simulator use the same estimator report.
// Held frames reuse the geometry and only refreshed maps pay for the scan.
export function slamWallReadout(wallSide) {
  let previous, report;
  return frame => {
    if (frame.curves !== previous) {
      previous = frame.curves;
      report = connectShortWallGaps(previous, wallSide);
    }
    return report.interpolatedCurves.length ? {...frame, ...report} : frame;
  };
}
