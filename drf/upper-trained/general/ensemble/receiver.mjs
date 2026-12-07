/** Select a frozen estimator by sensor contract and fleet size. All updates use the current prefix. */
const policy = {
  "direct-off-10": "primary",
  "direct-off-3": "primary",
  "nodirect-10": "blend-4096",
  "nodirect-3": "blend-4096"
};
export async function createRecovery(options) {
  const direct = options.mode === 'spline-slam-range';
  const choice = policy[(direct ? 'direct-off-' : 'nodirect-') + options.vehicles];
  const specialist = direct ? await import('../direct/upper-direct.mjs') : await import('../nodirect/receiver.mjs');
  const primary = await specialist.createRecovery(options);
  if (choice !== 'blend-4096') return primary;
  const joint = (await import('./joint.mjs')).createRecovery(options);
  const register = (await import('./registration.mjs')).createBlender();
  return {
    step(wire) {
      const first = primary.step(wire);
      return {...first, ...register(first, joint.step(wire))};
    },
    close() { primary.close?.(); joint.close?.(); }
  };
}
