// The largest lower median in the 32 original development scenes (both speeds,
// both fleets and three upper-wall routes) was 6 separated returns per pair.
// A missing pair contributes zero when deciding whether a majority agrees.
const developmentUpperBound = 6;

// Input: validated first survey [V][2] in metres and pair-labelled echo ranges.
// At most O(sum P_ij log P_ij) time and O(max P_ij) extra space, once per run.
export function hasDenseInitialEcho(wire, sigmaD) {
  const starts = wire.slamKnownStarts;
  const totalPairs = starts.length * (starts.length - 1) / 2;
  let densePairs = 0;
  for (const {i, j, paths} of wire.configs) {
    if (paths.length <= developmentUpperBound) continue;
    const a = starts[i - 1], b = starts[j - 1];
    const focal = Math.hypot(a[0] - b[0], a[1] - b[1]);
    const returns = paths.filter(p => p.dHat > focal).sort((p, q) => p.dHat - q.dHat);
    let previous, separated = 0;
    for (const p of returns) {
      if (previous && p.dHat - previous.dHat <= 3 * Math.hypot(p.sigmaD ?? sigmaD, previous.sigmaD ?? sigmaD)) continue;
      previous = p;
      if (++separated > developmentUpperBound) {
        densePairs++;
        break;
      }
    }
    if (2 * densePairs > totalPairs) return true;
  }
  return false;
}
