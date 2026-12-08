// Survey [N,2], pair-indexed echoes and the public receiver's current pose [N,2].
// Elapsed ticks are 1–100. Models retain their own causal per-pair histories.
export class PairCorrection {
  constructor(weights, coefficients, survey, {EchoFeatures, TemporalPairObserver}) {
    if (EchoFeatures) this.features = new EchoFeatures(survey);
    this.models = weights.map(({getWeights, kind}) => new TemporalPairObserver(getWeights(), kind, survey));
    this.coefficients = coefficients;
    this.heard = false;
  }

  step(reflections, prior) {
    return this.stepFeatures(this.features.step(reflections), prior);
  }

  stepFeatures(frame, prior) {
    const estimates = this.models.map(model => model.step(frame));
    this.heard ||= frame.edge.some(row => row[4] > 0);
    this.last = prior.map(([x, y], i) => {
      const correction = this.heard ? estimates.reduce((sum, q, k) => sum + this.coefficients[k] * (q[i] - x), 0) : 0;
      return [Math.max(this.last?.[i][0] ?? -Infinity, x + correction), y];
    });
    return this.last;
  }
}
