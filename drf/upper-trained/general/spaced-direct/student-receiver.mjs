import weights from './student-weights.mjs';

const fleetSize = 10;
const pairCount = fleetSize * (fleetSize - 1) / 2;
const dilations = [1, 2, 4, 8, 16, 32];
const zeros = n => Array(n).fill(0);
const matrix = () => Array.from({length: fleetSize}, () => zeros(fleetSize));
const mean = rows => rows[0].map((_, j) => rows.reduce((sum, row) => sum + row[j], 0) / rows.length);
const sigmoid = x => 1 / (1 + Math.exp(-x));

function affine(name, input) {
  return weights[name + '.weight'].map((row, i) => {
    let sum = weights[name + '.bias'][i];
    for (let j = 0; j < input.length; j++) sum += row[j] * input[j];
    return sum;
  });
}

function mlp(name, input) {
  return affine(name + '.2', affine(name + '.0', input).map(x => x * sigmoid(x)));
}

function normalize(name, values) {
  const average = values.reduce((sum, x) => sum + x, 0) / values.length;
  const invStd = 1 / Math.sqrt(values.reduce((sum, x) => sum + (x - average) ** 2, 0) / values.length + 1e-5);
  return values.map((x, j) => (x - average) * invStd * weights[name + '.weight'][j] + weights[name + '.bias'][j]);
}

// Direct links and bistatic echoes [m] are symmetric, indexed by one-based vehicle IDs.
// Each edge has 14 features, including echo availability and causal lags of 1, 4, 12.
function measurePairs(wire, previousEcho, everObserved) {
  const direct = matrix(), echo = previousEcho.map(row => row.slice());
  const observed = matrix(), spread = matrix();
  for (const {i, j, dHat} of wire.slamDirectRanges) direct[i - 1][j - 1] = direct[j - 1][i - 1] = dHat;
  for (const {i, j, paths} of wire.configs) {
    if (!paths.length) continue;
    let low = Infinity, high = -Infinity;
    for (const {dHat} of paths) {
      low = Math.min(low, dHat);
      high = Math.max(high, dHat);
    }
    const a = i - 1, b = j - 1;
    echo[a][b] = echo[b][a] = low;
    observed[a][b] = observed[b][a] = 1;
    everObserved[a][b] = everObserved[b][a] = 1;
    spread[a][b] = spread[b][a] = Math.min(60, high - low);
  }
  return {direct, echo, observed, spread};
}

// Two simultaneous stress updates move predicted separations toward measured direct ranges.
function projectRanges(positions, direct) {
  for (let iteration = 0; iteration < 2; iteration++) {
    positions = positions.map(([x, y], i) => {
      let ax = 0, ay = 0;
      for (let j = 0; j < fleetSize; j++) {
        if (direct[i][j] <= 0) continue;
        const dx = x - positions[j][0], dy = y - positions[j][1];
        const distance = Math.sqrt(dx * dx + dy * dy + 1e-5);
        const gain = (direct[i][j] - distance) / (distance + .02);
        ax += gain * dx;
        ay += gain * dy;
      }
      return [x + .35 * ax / (fleetSize - 1), y + .35 * ay / (fleetSize - 1)];
    });
  }
  return positions;
}

// Input is the current permitted sensor packet and the native Direct estimate [10,2].
// Output is a world-frame estimate [10,2] in metres. Work per packet is quadratic
// in fleet size for edge embeddings. History is bounded by 12 range matrices and
// 2*dilation temporal vectors of width 48 per layer.
export function createRandomTenCorrection() {
  let first, anchor, firstBase, firstCenter, previousBase, previousRelative, output, offset;
  let disabled = false, speedSum = 0, previousEcho = matrix();
  const history = [], everObserved = matrix(), temporalHistory = dilations.map(() => []);

  return {step(wire, base) {
    const t = wire.t - 1;
    // A delayed registration or missing direct graph breaks this temporal model's input history.
    // Permanently resume the native estimate, preserving forward motion across the transition.
    if (!first && t !== 0 || wire.slamDirectRanges?.length !== pairCount || base.some(p => !p)) disabled = true;
    if (disabled) {
      if (!output) return base;
      output = base.map((p, i) => p && output[i] && p[0] < output[i][0] ? [output[i][0], p[1]] : p);
      return output;
    }
    const pair = measurePairs(wire, previousEcho, everObserved);
    const {direct, echo, observed, spread} = pair;
    const center = mean(base), relative = base.map(([x, y]) => [x - center[0], y - center[1]]);
    if (t === 0) {
      first = pair;
      anchor = wire.slamAnchorStart.slice();
      firstBase = base;
      firstCenter = center;
    }
    const lag = k => history[Math.max(0, history.length - k)] ?? first;
    const lag1 = lag(1), lag4 = lag(4), lag12 = lag(12);
    const nodes = base.map(([x, y], i) => {
      const pooled = zeros(16);
      let v1Edge = zeros(16);
      for (let j = 0; j < fleetSize; j++) {
        if (i === j) continue;
        const r = echo[i][j], d = direct[i][j], seen = observed[i][j];
        const edge = mlp('edge', [
          r / 45, seen, everObserved[i][j], spread[i][j] / 20,
          (r - first.echo[i][j]) / 25, d / 14, (d - first.direct[i][j]) / 12,
          (r - previousEcho[i][j]) * seen / 3, d - lag1.direct[i][j],
          (r - lag4.echo[i][j]) * seen / 8, (d - lag4.direct[i][j]) / 4,
          (r - lag12.echo[i][j]) * seen / 16, (d - lag12.direct[i][j]) / 8,
          Math.min(3, Math.sqrt(Math.max(.04, r * r - d * d)) / 45)
        ]);
        if (j === 0) v1Edge = edge;
        for (let k = 0; k < pooled.length; k++) pooled[k] += edge[k] / (fleetSize - 1);
      }
      const initial = firstBase[i];
      const delta = t ? base[i].map((v, j) => v - previousBase[i][j]) : [0, 0];
      const relDelta = t ? relative[i].map((v, j) => v - previousRelative[i][j]) : [0, 0];
      // Route one-hot in training order (corridor-following, random, straight).
      return mlp('node', [
        +(i === 0), anchor[0] / 6, anchor[1] / 18,
        (initial[0] - anchor[0]) / 9, (initial[1] - anchor[1]) / 9,
        observed[i].reduce((a, b) => a + b, 0) / (fleetSize - 1), 0, 1, 0,
        relative[i][0] / 9, relative[i][1] / 9, (x - initial[0]) / 80, (y - initial[1]) / 12,
        ...delta, ...relDelta, ...pooled, ...v1Edge
      ]);
    });

    let context = mlp('enc', [...mean(nodes), ...nodes[0].map((_, j) => Math.max(...nodes.map(row => row[j])))]);
    dilations.forEach((gap, layer) => {
      const key = 'blocks.' + layer, history = temporalHistory[layer];
      const values = normalize(key + '.norm', context);
      const kernel = weights[key + '.depth.weight'], bias = weights[key + '.depth.bias'];
      const filtered = values.map((x, j) => {
        const taps = kernel[j][0];
        return bias[j] + (history[history.length - 2 * gap]?.[j] ?? 0) * taps[0]
          + (history[history.length - gap]?.[j] ?? 0) * taps[1] + x * taps[2];
      });
      const mixed = mlp(key + '.mix', filtered);
      context = context.map((x, j) => x + mixed[j]);
      history.push(values);
      if (history.length > 2 * gap) history.shift();
    });
    context = normalize('last', context);
    const raw = mlp('read', context);
    if (t) speedSum += .02 + Math.log1p(Math.exp(Math.min(50, raw[1])));
    const taper = (1 + Math.cos(Math.PI * Math.max(0, Math.min(1, (t - 79) / 20)))) / 2;
    const dx = sigmoid(raw[0]) * (speedSum - (center[0] - firstCenter[0]) + 3 * raw[2]) * taper + 2.5 * raw[3];
    const dy = 3.5 * raw[4], angle = .32 * Math.tanh(raw[5]), cos = Math.cos(angle), sin = Math.sin(angle);
    const residual = nodes.map(row => mlp('adjust', [...row, ...context])), average = mean(residual);
    const prediction = relative.map(([x, y], i) => [
      center[0] + dx + cos * x - sin * y + 3 * (residual[i][0] - average[0]),
      center[1] + dy + sin * x + cos * y + 3 * (residual[i][1] - average[1])
    ]);
    const fitted = projectRanges(prediction, direct);
    if (!t) offset = fitted[0].map((x, j) => x - anchor[j]);
    output = fitted.map(([x, y], i) => [
      t ? Math.max(output[i][0], x - offset[0]) : x - offset[0], y - offset[1]
    ]);
    if (!t) output[0] = anchor.slice();
    previousBase = base;
    previousRelative = relative;
    previousEcho = echo;
    history.push({echo, direct});
    if (history.length > 12) history.shift();
    return output;
  }};
}
