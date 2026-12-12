import test from 'node:test';
import assert from 'node:assert/strict';
import {echoProtocol} from '../../drf/echo-comparison.mjs';
import {experimentSettings, simulatorSettings} from '../../drf/experiment-settings.mjs';
import {workerMethod} from '../../drf/method-client.mjs';
import {independentPoseRevision, randomPoseReadoutRevision} from '../../drf/near-echo-revision.mjs';

const scene = {scene:'layered', wallSide:'upper', route:'random', rightMethod:'spline-slam',
  vehicles:10, snapshots:100, sigmaP:0, sigmaD:.4, resolution:.6, specular:true, roughness:0, lambda0:0};

test('the echo GRU is limited to its evaluated route, sensor and fleet conditions', () => {
  for (const speedProfile of ['native','variable']) {
    const settings = simulatorSettings({...scene, speedProfile});
    assert.equal(settings.randomPoseReadoutRevision, randomPoseReadoutRevision);
    assert.equal(echoProtocol(settings).guarded.parameters.randomPoseReadoutRevision, randomPoseReadoutRevision);
  }
  for (const change of [
    {route:'straight'}, {route:undefined}, {route:undefined, wallSide:'both'}, {route:undefined, wallSide:'lower'},
    {rightMethod:'spline-slam-range'}, {rightMethod:'wmp'}, {vehicles:3}, {vehicles:9}, {snapshots:99}, {snapshots:101},
    {sigmaP:.1}, {sigmaD:.5}, {resolution:.8}, {specular:false}, {roughness:2, lambda0:10},
  ]) {
    const settings = simulatorSettings({...scene, ...change});
    assert.equal(settings.randomPoseReadoutRevision, undefined, JSON.stringify(change));
    assert.equal(echoProtocol(settings).guarded.parameters?.randomPoseReadoutRevision, undefined);
  }
});

test('a recorded run and its worker carry the recorded position readout version', async () => {
  const current = simulatorSettings(scene);
  const {randomPoseReadoutRevision: recorded, ...archived} = current;
  assert.equal(recorded, randomPoseReadoutRevision);
  for (const [saved, expected] of [[current, recorded], [archived, undefined]]) {
    const input = experimentSettings(saved);
    const worker = {postMessage(init) { this.init = init; }, terminate() {}};
    const client = workerMethod(worker, 'guarded', input, [0,100,-20,50]);
    worker.onmessage({data:{type:'initialized'}});
    await client.ready;
    assert.equal(input.independentPoseRevision, independentPoseRevision);
    assert.equal(input.randomPoseReadoutRevision, expected);
    assert.equal(worker.init.independentPoseRevision, independentPoseRevision);
    assert.equal(worker.init.randomPoseReadoutRevision, expected);
    assert.equal(echoProtocol({...worker.init, sigmaD:worker.init.sigmaR}).guarded.parameters.randomPoseReadoutRevision, expected);
    client.close();
  }
});
