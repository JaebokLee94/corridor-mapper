import { realRoots, evaluatePolynomial } from './poly.mjs';

// The map's horizontal extent is used only for rendering and evaluation.
export function wallXRange(scenario) {
  const interval = scenario?.wallGeneration?.validationFleet?.wallInterval;
  if (interval) return interval;
  let min = Infinity, max = -Infinity;
  const include = x => { min = Math.min(min, x); max = Math.max(max, x); };
  if (scenario?.spans?.length) {
    for (const { C } of scenario.spans) {
      const x = C.map(row => row[0]);
      include(x[0]);
      include(evaluatePolynomial(x, 1));
      if (x[2] || x[3]) {
        for (const u of realRoots([x[1], 2*x[2], 3*x[3]])) include(evaluatePolynomial(x, u));
      }
    }
  } else {
    for (const wall of scenario?.walls ?? []) for (const point of wall) include(point[0]);
  }
  return min <= max ? [min, max] : null;
}

// Clip an ordered [x,y] polyline in metres. A path can leave and re-enter the
// strip, so each connected piece is returned separately. O(n) time and output.
export function clipWallPath(points, range) {
  if (!points.length) return [];
  if (!range) return [points];
  const [lo, hi] = range;
  const inside = x => x >= lo && x <= hi;
  if (points.every(p => inside(p[0]))) return [points];
  const pieces = [];
  let piece = null;
  for (let i = 1; i < points.length; i++) {
    const a = points[i - 1], b = points[i];
    if (Math.max(a[0], b[0]) < lo || Math.min(a[0], b[0]) > hi) continue;
    const cut = p => {
      if (inside(p[0])) return p;
      const x = p[0] < lo ? lo : hi;
      return [x, a[1] + (b[1] - a[1]) * ((x - a[0]) / (b[0] - a[0]))];
    };
    if (!piece) {
      piece = [cut(a)];
      pieces.push(piece);
    }
    const end = cut(b), previous = piece.at(-1);
    if (previous[0] !== end[0] || previous[1] !== end[1]) piece.push(end);
    if (!inside(b[0])) piece = null;
  }
  return pieces;
}
