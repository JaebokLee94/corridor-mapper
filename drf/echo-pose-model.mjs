import weights from './models/echo-pose.mjs?v=20261204-echo-only-joint';
import {EchoFeatures} from './echo-pose-features.mjs?v=20261204-echo-only-joint';

const EDGE_WIDTH = 24;
const NODE_WIDTH = 32;
const HIDDEN_WIDTH = 40;

function affine(matrix, bias, input, activation) {
  return matrix.map((row, index) => {
    let sum = bias[index];
    for (let k = 0; k < row.length; k++) sum += row[k] * input[k];
    return activation ? activation(sum) : sum;
  });
}

function linear(layer, input, activation) {
  return affine(weights[layer + '.weight'], weights[layer + '.bias'], input, activation);
}

function sigmoid(x) {
  return 1 / (1 + Math.exp(-x));
}

// PyTorch's GRU packs reset, update and candidate weights in this order.
function updateHidden(input, previous) {
  const a = affine(weights['gru.weight_ih_l0'], weights['gru.bias_ih_l0'], input);
  const b = affine(weights['gru.weight_hh_l0'], weights['gru.bias_hh_l0'], previous);
  return previous.map((value, k) => {
    const reset = sigmoid(a[k] + b[k]);
    const update = sigmoid(a[k + HIDDEN_WIDTH] + b[k + HIDDEN_WIDTH]);
    const candidate = Math.tanh(a[k + 2 * HIDDEN_WIDTH] + reset * b[k + 2 * HIDDEN_WIDTH]);
    return (1 - update) * candidate + update * value;
  });
}

// Input is one survey starts[V][2] (m), followed by unordered reflected
// lengths for each zero-based vehicle pair. Output is world positions [V][2].
// Shared edge embeddings, vehicle weights and fleet pooling are equivariant to
// vehicle relabelling. State contains per-edge filters and one GRU per vehicle.
// Time O(V² F H + V H²) per frame, persistent space O(V² F + V H).
export class EchoPosePredictor {
  constructor(starts) {
    this.starts = starts.map(p => p.slice());
    this.last = starts.map(p => p.slice());
    this.features = new EchoFeatures(starts);
    this.hidden = starts.map(() => Array(HIDDEN_WIDTH).fill(0));
    this.integral = starts.map(() => [0, 0]);
    this.initialOffset = null;
  }

  step(links) {
    const edge = this.features.step(links);
    const count = this.starts.length;
    const active = Array(count).fill(false);
    for (const {i, j, paths} of links) {
      if (paths.some(p => Number.isFinite(p.dHat) && p.dHat > 0)) active[i] = active[j] = true;
    }

    const local = [];
    const global = Array(NODE_WIDTH).fill(0);
    for (let i = 0; i < count; i++) {
      const mean = Array(EDGE_WIDTH).fill(0);
      const maximum = Array(EDGE_WIDTH).fill(-10);
      for (let j = 0; j < count; j++) {
        if (i === j) continue;
        const start = (i * count + j) * EDGE_WIDTH;
        const first = linear('edge1', edge.subarray(start, start + EDGE_WIDTH), Math.tanh);
        const embedding = linear('edge2', first, Math.tanh);
        for (let k = 0; k < EDGE_WIDTH; k++) {
          mean[k] += embedding[k] / (count - 1);
          maximum[k] = Math.max(maximum[k], embedding[k]);
        }
      }
      const node = linear('node', [...mean, ...maximum], Math.tanh);
      local.push(node);
      for (let k = 0; k < NODE_WIDTH; k++) global[k] += node[k] / count;
    }

    const firstFrame = this.initialOffset === null;
    if (firstFrame) this.initialOffset = [];
    return local.map((node, i) => {
      const hidden = updateHidden([...node, ...global], this.hidden[i]);
      this.hidden[i] = hidden;
      const raw = linear('out2', linear('out1', hidden, Math.tanh));
      const offset = [10 * Math.tanh(raw[2]), 10 * Math.tanh(raw[3])];
      if (firstFrame) {
        this.initialOffset.push(offset);
      } else if (active[i]) {
        for (let k = 0; k < 2; k++) this.integral[i][k] += 1.5 * Math.tanh(raw[k]);
        this.last[i] = this.starts[i].map((v, k) =>
          v + this.integral[i][k] + (offset[k] - this.initialOffset[i][k]));
      }
      return this.last[i].slice();
    });
  }
}
