// Analytic reflection across the single horizontal wall y=23. Vehicle i's
// motion and direct lengths are used only by the independent sensor fixture.
function trajectory(vehicles, t) {
  const s = t - 1;
  return Array.from({ length: vehicles }, (_, i) => [
    8 + i * 0.93 + (0.43 + 0.011 * i) * s,
    -4 + ((i * i + 2 * i) % 11) * .67 + (.06 - .007 * i) * s,
  ]);
}
export function fixture(vehicles, direct, t) {
  const wallY = 23, positions = trajectory(vehicles, t);
  const packet = { t, configs: [] };
  if (t === 1) {
    if (direct) {
      packet.slamAnchorStart = positions[0];
      packet.slamAnchorHeadingRad = Math.atan2(.06, .43);
    } else packet.slamKnownStarts = positions;
  }
  if (direct) packet.slamDirectRanges = [];
  for (let i = 0; i < vehicles; i++) for (let j = i + 1; j < vehicles; j++) {
    const [ax, ay] = positions[i], [bx, by] = positions[j];
    const echo = Math.hypot(ax - bx, 2 * wallY - ay - by);
    const paths = (t + i + j) % 17 === 0 ? [] : [{ dHat: echo, sigmaD: .4 }];
    packet.configs.push({ i: i + 1, j: j + 1, paths });
    if (direct) packet.slamDirectRanges.push({ i: i + 1, j: j + 1, dHat: Math.hypot(ax - bx, ay - by), sigmaD: .4 });
  }
  return packet;
}
export function truth(vehicles) {
  return {
    walls: [[], [[0, 23], [100, 23]]],
    truth: Array.from({length: 100}, (_, i) => ({configs: [], p: trajectory(vehicles, i + 1)})),
  };
}
