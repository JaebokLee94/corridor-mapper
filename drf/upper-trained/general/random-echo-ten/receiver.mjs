import weights from './weights.mjs';

const clip = (value, bound) => Math.max(-bound, Math.min(bound, value));
const mean = rows => rows[0].map((_, j) => rows.reduce((sum, row) => sum + row[j], 0) / rows.length);
const difference = (a, b) => a.map((value, i) => value - b[i]);
const sigmoid = x => 1 / (1 + Math.exp(-x));

function observe(state, name, value) {
  if (value === null) return [0, 0, 0];
  const filter = state[name] ??= {initial:value, fast:value, slow:value};
  filter.fast += .28 * (value - filter.fast);
  filter.slow += .055 * (value - filter.slow);
  return [clip(value - filter.fast, 8), clip(filter.fast - filter.slow, 12),
    clip(filter.slow - filter.initial, 25)];
}

function affine(row, matrix, bias) {
  return bias.map((value, j) => {
    for (let k = 0; k < row.length; k++) value += row[k] * matrix[j][k];
    return value;
  });
}

// Native positions [N,2] (m), observed pair-labelled echo lengths (m) -> reported [N,2] (m).
// Features use up to 16 past native poses and running per-edge filters. Hidden state is [N,24].
// Time O(number of echoes + N²D + NH(D+H)), memory O(N² + N(16+H)) for fixed feature count D.
export function createRandomEchoReadout(n) {
  const pairCount = n * (n-1) / 2, hiddenSize = weights.head[0].length;
  const edges = Array.from({length:pairCount}, () => ({}));
  const memory = Array.from({length:n}, () => Array(hiddenSize).fill(0));
  const shift = Array.from({length:n}, () => [0, 0]), history = [];
  let starts, initialCentre;

  return (positions, configs) => {
    const centre = mean(positions);
    starts ??= positions.map(row => [...row]);
    initialCentre ??= centre;
    const relative = positions.map(row => difference(row, centre));
    const spread = centre.map((_, axis) => Math.sqrt(relative.reduce((sum, row) => sum + row[axis]**2, 0) / n));
    const velocity = (span, i) => {
      const age = Math.min(span, history.length);
      return age ? difference(positions[i], history[history.length-age][i]).map(v => v / age) : [0, 0];
    };
    // The receiver validates unique one-based IDs; sparse or permuted packets retain their pair order.
    const paths = Array(pairCount);
    for (const pair of configs) {
      const a = Math.min(pair.i, pair.j), b = Math.max(pair.i, pair.j);
      paths[(a-1)*(2*n-a)/2+b-a-1] = pair.paths;
    }
    const sensors = positions.map(() => []);
    for (let i = 0, k = 0; i < n; i++) for (let j = i+1; j < n; j++, k++) {
      const echoes = paths[k] ?? [], valid = echoes.length > 0;
      const length = valid ? echoes.reduce((shortest, p) => Math.min(shortest, p.dHat), Infinity) : 0;
      const [dx, dy] = difference(positions[j], positions[i]), base = Math.hypot(dx, dy);
      const height = valid ? .5 * Math.sqrt(Math.max(0, length**2 - base**2)) : 0;
      const echoMotion = observe(edges[k], 'echo', valid ? length : null);
      const heightMotion = observe(edges[k], 'height', valid ? height : null);
      const common = [+valid, Math.log1p(echoes.length), base, length, valid ? length-base : 0,
        height, ...echoMotion, ...heightMotion];
      for (const [index, sign] of [[i, 1], [j, -1]]) {
        const ux = sign*dx / Math.max(.25, base), uy = sign*dy / Math.max(.25, base);
        sensors[index].push([...common, ux*height, uy*height, ux*echoMotion[1], uy*echoMotion[1]]);
      }
    }
    const local = sensors.map(rows => {
      const average = mean(rows);
      const rms = [2, 5, 7].map(k => Math.sqrt(rows.reduce((s, row) => s + (row[k]-average[k])**2, 0) / rows.length));
      return [...average, ...rms];
    });
    const global = mean(local), previous = history.at(-1);
    const result = positions.map((position, i) => {
      const features = [...difference(position, starts[i]), ...difference(centre, initialCentre),
        ...relative[i], ...difference(starts[i], initialCentre), ...velocity(4, i), ...velocity(16, i),
        ...spread, ...local[i], ...global];
      const scaled = features.map((v, j) => clip((v-weights.mean[j]) / weights.scale[j], 6));
      const input = affine(scaled, weights.wih, weights.bih);
      const state = affine(memory[i], weights.whh, weights.bhh);
      // PyTorch GRU gates are reset, update, new. Reset applies to the hidden affine, including its bias.
      memory[i] = memory[i].map((old, h) => {
        const reset = sigmoid(input[h]+state[h]), update = sigmoid(input[hiddenSize+h]+state[hiddenSize+h]);
        const candidate = Math.tanh(input[2*hiddenSize+h] + reset*state[2*hiddenSize+h]);
        return (1-update)*candidate + update*old;
      });
      if (!previous) return position.slice();
      const prediction = affine(memory[i], weights.head, weights.bias);
      return position.map((v, axis) => {
        const target = 6*Math.tanh(prediction[axis]/6);
        const step = clip(target-shift[i][axis], .25);
        shift[i][axis] += axis === 0 ? Math.max(previous[i][0]-v, step) : step;
        return v+shift[i][axis];
      });
    });
    history.push(positions.map(row => row.slice()));
    if (history.length > 16) history.shift();
    return result;
  };
}
