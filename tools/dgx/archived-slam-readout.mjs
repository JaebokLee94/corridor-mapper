// Each invocation receives measured odometry and echoes plus starts inferred by the archived SLAM solver.
// CPU: track association, common tangents and spline updates. CUDA: candidate stationary distance scan.
import {readFileSync} from 'node:fs';
import {EchoSpline} from '../../drf/echospline.mjs';
import {stationaryCandidates} from './stationary.mjs';

const {u, q, offset, echo} = JSON.parse(readFileSync(0,'utf8'));
const pairs = q.flatMap((_, i) => q.slice(i + 1).map((_, k) => [i, i + k + 1]));
let cudaCalls = 0;
const engine = new EchoSpline({
  upper: true,
  initializer: 'common-tangent',
  stationaryCandidates(x, observations, sign) {
    const mark = stationaryCandidates(x, observations, sign);
    if (!mark) return null;
    return heights => {
      cudaCalls++;
      return mark(heights);
    };
  }
});
for (const [t, frame] of u.entries()) {
  const positions = frame.map((v, i) => [q[i][0] + v[0], q[i][1] + v[1]]);
  const configs = pairs.map(([i, j], pair) => {
    const slot = t * pairs.length + pair;
    return {i: i + 1, j: j + 1, pHat_i: positions[i], pHat_j: positions[j],
      paths: echo.slice(offset[slot], offset[slot + 1]).map(dHat => ({dHat}))};
  });
  engine.observe({t: t + 1, configs});
}
const {curves} = engine.estimate();
console.log(JSON.stringify({curves, cudaCalls}));
