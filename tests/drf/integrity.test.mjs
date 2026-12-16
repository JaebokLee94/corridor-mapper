import test from 'node:test';
import assert from 'node:assert/strict';
import fs from 'node:fs';
import { createHash } from 'node:crypto';
import { METHOD_PROTOCOL, protocolForFleet } from '../../drf/comparison.mjs';
import { EchoComparison, echoProtocol } from '../../drf/echo-comparison.mjs';
const root = new URL('../../', import.meta.url);
const read = path => fs.readFileSync(new URL(path, root));
const sha = bytes => createHash('sha256').update(bytes).digest('hex');
test('approved display changes preserve all 43 other protected source/artifact files', () => {
  const baseline = JSON.parse(read('tests/drf/baseline-hashes.json'));
  const allowed = new Set(['index.html', 'surf/style.css', 'surf/map.mjs']);
  // Python bytecode is ignored, runtime-specific output, not a protected source.
  assert.equal(Object.keys(baseline.sha256).length, 46);
  for (const path of Object.keys(baseline.sha256)) assert.doesNotMatch(path, /(^|\/)__pycache__\/|\.pyc$/);
  // The archived hashes predate the change of commit IDs. Only reverse the
  // two literal Git references in the replay scripts before checking their bytes.
  const replayRefs = {
    'tests/environment_compatibility.js': ['1b3f9bf', '5b03dc7', 2],
    'tests/validate_reflection.js': ['bb6f0a31486501e77c39053b51b0a56c4a153c14', 'e7e55a4e94b1d807a11f12b6700fd61bb12f6765', 1],
  };
  for (const [path, hash] of Object.entries(baseline.sha256)) {
    if (allowed.has(path)) continue;
    let bytes = read('legacy/' + path);
    if (replayRefs[path]) {
      const [current, original, count] = replayRefs[path];
      const parts = bytes.toString('latin1').split(current);
      assert.equal(parts.length - 1, count, path);
      bytes = Buffer.from(parts.join(original), 'latin1');
    }
    assert.equal(sha(bytes), hash, path);
  }
});
test('displayed DRF core hash covers actual field, reuse cache and wire sources', () => {
  const provenance = JSON.parse(read('drf/provenance.json')), hash = createHash('sha256');
  const paths = ['drf/field.mjs', 'drf/field-reuse.mjs', 'drf/wire.mjs'];
  assert.deepEqual(Object.keys(provenance.coreFiles), paths);
  for (const path of paths) {
    assert.equal(sha(read(path)), provenance.coreFiles[path], path);
    hash.update(path).update('\0').update(read(path)).update('\0');
  }
  assert.equal(hash.digest('hex'), provenance.coreHash);
});

test('public provenance names the current operating points and their development source', () => {
  const {comparison} = JSON.parse(read('drf/provenance.json'));
  assert.equal(comparison.guardedLogThreshold, METHOD_PROTOCOL.guarded.threshold);
  assert.equal(comparison.baselineLogThreshold, METHOD_PROTOCOL.baseline.threshold);
  assert.equal(comparison.thresholdSource, METHOD_PROTOCOL.guarded.tuning.id);
  assert.equal(comparison.refinement, METHOD_PROTOCOL.guarded.refinement);
  assert.equal(comparison.clustering, METHOD_PROTOCOL.guarded.clustering);
  for (const vehicles of [3,10]) {
    const {threshold,parameters}=protocolForFleet(vehicles).guarded;
    assert.deepEqual(comparison.guardedFleetProfiles[vehicles],{threshold,...parameters});
  }
});

test('straight-route runs instantiate the published fleet settings and keep them fixed across seeds', () => {
  const {paperUpperFleetProfiles} = JSON.parse(read('drf/provenance.json')).comparison;
  for (const vehicles of [3,10]) {
    const {threshold,...parameters} = paperUpperFleetProfiles[vehicles];
    for (const [seed,sigmaDGeometry] of [[1,.33],[3296639392,3]]) {
      const input = {scene:'paper-upper',vehicles,seed,sigmaDGeometry,sigmaD:.4};
      const run = new EchoComparison(input,[0,100,-20,50]);
      assert.equal(run.protocol.guarded.threshold,threshold);
      assert.deepEqual(run.protocol.guarded.parameters,parameters);
      for (const [key,value] of Object.entries(parameters)) assert.equal(run.wmp[key],value);
    }
    assert.deepEqual(echoProtocol({scene:'layered',vehicles}).guarded,protocolForFleet(vehicles).guarded);
  }
  assert.deepEqual(echoProtocol({scene:'paper-upper',vehicles:5}).guarded,protocolForFleet(5).guarded);
});

test('historical 160-run evidence matches archived numerical sources and unchanged estimator sources', () => {
  const report = JSON.parse(read('tests/drf/validation-results.json'));
  // Exact bytes from Git commit dfd6cb2729aa5189d0f6adc14f4e48ac8fdd0667.
  // These historical fixtures do not validate the new two-layer wall model.
  const archived = new Set(['drf/wall.mjs', 'drf/scenario.mjs', 'drf/sweep.mjs', 'drf/evaluate.mjs', 'drf/specular.mjs', 'drf/field.mjs']);
  for (const [path, hash] of Object.entries(report.integrity.initialSHA256)) {
    const source = path === 'wall_metrics.js' ? 'legacy/wall_metrics.js' : archived.has(path) ? `tests/drf/legacy-source/${path.slice(4)}` : path;
    assert.equal(sha(read(source)), hash, source);
    assert.equal(report.integrity.finalSHA256[path], hash, path);
  }
  assert.equal(report.execution.completed, 160);
  assert.equal(report.execution.errors, 0);
  assert.equal(report.acceptance.referenceWithinTolerance, report.acceptance.failed === 0);
  assert.equal(report.acceptance.passed + report.acceptance.failed, report.acceptance.comparisons);
});
