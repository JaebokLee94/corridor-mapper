import { isGatMethod } from './right-methods.mjs?v=20261207-short-gaps';

const gpuMethods = new Set(['spline-cnn', 'spline-cnn-fast', 'arc']);
const fleetGpuSplines = new Set(['echoSpline', 'vehicle-adaptive', 'spline-cnn', 'spline-cnn-fast']);

// shortcut: Auto is measured on M4 Chrome at 3/10 vehicles; remeasure for other hardware or fleet sizes.
export function computationDevice(input, method) {
  const requested = input.computeDevice ?? 'auto';
  const spline = input.echoBackend ?? 'auto';
  if (!['auto', 'cpu', 'gpu'].includes(requested) || !['auto', 'cpu', 'gpu'].includes(spline))
    throw new RangeError('Unknown computation device');
  const autoNeural = gpuMethods.has(method) || isGatMethod(method) && input.vehicles >= 10;
  const automaticSpline = input.vehicles >= 10 && fleetGpuSplines.has(method);
  return { requested, neural: requested === 'gpu' || requested === 'auto' && autoNeural,
    spline: requested !== 'cpu' && (spline === 'gpu' || spline === 'auto' && (requested === 'gpu' || requested === 'auto' && automaticSpline)) };
}
