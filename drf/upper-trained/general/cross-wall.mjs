// Direct output remains the pose and support authority. The auxiliary
// echo receiver starts from the t=1 Direct estimates, including the measured
// V1 anchor. No other surveyed coordinates or post-start poses enter it.
// For B native vertices and K auxiliary paths of at most L vertices this
// readout costs O(B (K + log L)), O(B) output memory plus one receiver.
function height(paths,x) {
  for (const path of paths) {
    if (path.length < 2 || x < path[0][0] || x > path.at(-1)[0]) continue;
    let lo = 0, hi = path.length - 1;
    while (hi - lo > 1) {
      const mid = (lo + hi) >> 1;
      if (path[mid][0] < x) lo = mid;
      else hi = mid;
    }
    const [a,h] = path[lo], [b,k] = path[hi];
    if (b > a) return h + (k-h)*(x-a)/(b-a);
  }
}

export function createCrossWall(echo) {
  let prior, priorEcho, output;
  return (wire, direct) => {
    // Incomplete first-frame direct ranges can leave some vehicles
    // unregistered. Never initialise them later from a newer frame.
    if (wire.t === 1 && !direct.estimatedPoses.every(p => p?.every(Number.isFinite))) echo = null;
    if (!echo) return direct;
    const packet = {t:wire.t, configs:wire.configs};
    if (wire.t === 1) packet.slamKnownStarts = direct.estimatedPoses.map(p => p.slice());
    const other = echo.step(packet);
    if (direct.curves !== prior || other.curves !== priorEcho) {
      prior = direct.curves;
      priorEcho = other.curves;
      // Preserve the observed x support, gap metadata and original world frame.
      const mix = paths => paths.map(path => path.map(([x,y]) => {
        const z = height(priorEcho,x);
        return [x, z === undefined ? y : y + .75*(z-y)];
      }));
      output = {curves:mix(prior)};
      for (const key of ['supportedCurves','interpolatedCurves']) {
        if (direct[key]) output[key] = direct[key] === prior ? output.curves : mix(direct[key]);
      }
    }
    return {...direct, ...output};
  };
}
