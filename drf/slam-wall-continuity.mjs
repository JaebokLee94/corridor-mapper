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

function canBridge(left, right) {
  const a = left.at(-1), b = right[0], dx = b[0] - a[0], dy = b[1] - a[1];
  if (dx <= 0 || Math.hypot(dx, dy) > maxGapM ||
      dx > a[0] - left[0][0] || dx > right.at(-1)[0] - b[0]) return false;
  const s = endpointSlope(left, false), t = endpointSlope(right, true), angle = Math.atan2(dy, dx);
  // A parallel but offset fragment can pass the angle tests. Test the actual
  // displacement against the mean endpoint tangent, measured along its normal.
  const mean = (s + t) / 2;
  return Math.abs(angle - Math.atan(s)) <= maxAngle && Math.abs(angle - Math.atan(t)) <= maxAngle &&
    Math.abs(dy - mean * dx) / Math.hypot(1, mean) <= maxNormalErrorM;
}

/** Boundary-preserving readout of ordered SLAM fragments [fragment][point][x,y].
 * Each side is emitted as increasing, nonoverlapping x runs. Both-wall mapping
 * concatenates the independent sides. Only an x reset identifies that boundary
 * without extra labels. An ambiguous order or a sparse isolated tip stays open.
 * O(vertices) time and O(vertices) output in the worst case. No truth or state.
 */
export function connectShortWallGaps(curves, wallSide = 'upper') {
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
    if (i === resets[0] || !canBridge(left, right)) {
      joined.push(right);
      continue;
    }
    interpolatedCurves.push([left.at(-1), right[0]]);
    // Copy a supported run only once, and keep its original vertex coordinates.
    if (joined.at(-1) === left) joined[joined.length-1] = left.slice();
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
