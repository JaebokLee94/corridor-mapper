import { preparePublicScenario } from './public-measure.mjs?v=20261214-drive';
import { runExperiment } from './sweep.mjs?v=20261214-drive&vehicle=1&accuracy=dec8-fit-v2&pose=echo-gru1&wall=reflectors1&spline=consensus1&spans=1';
self.onmessage = async ({ data }) => {
  if (data.type !== 'run') return;
  try {
    const result = await runExperiment(data.input,undefined,preparePublicScenario);
    self.postMessage({ type: 'result', id: data.id, result }, [result.final.Dbar.buffer, result.final.betaHat.buffer]);
  } catch (error) { self.postMessage({ type: 'error', id: data.id, message: error.message }); }
};
