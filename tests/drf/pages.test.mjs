import test from 'node:test';
import assert from 'node:assert/strict';
import { existsSync, readFileSync, readdirSync } from 'node:fs';
import { execFileSync } from 'node:child_process';
import { runtimeFiles } from '../../tools/pages-manifest.mjs';

test('Pages ships the original simulator with all dependencies and no design preview', () => {
  const root = new URL('../../', import.meta.url), output = new URL('_site/', root);
  execFileSync(process.execPath, ['tools/build-pages.mjs'], { cwd: root });
  const files = readdirSync(output, { recursive: true }).filter(path => existsSync(new URL(path, output)) && /\.[a-z]+$/.test(path));
  assert.deepEqual(files.filter(path => path.endsWith('.html')).sort(), ['drf.html']);
  assert.deepEqual(files.sort(), [...runtimeFiles].sort());
  for (const path of ['server-client.mjs', 'simulation-codec.mjs', 'run-engine.mjs', 'run.worker.mjs', 'baseline.mjs', 'comparison.mjs', 'compare.worker.mjs', 'scenario.worker.mjs', 'field.worker.mjs', 'eval.worker.mjs', 'sweep.worker.mjs', 'pspt.worker.mjs', 'pspt.mjs', 'pspt-math.mjs', 'pspt-ridges.mjs', 'pspt-evaluate.mjs',
    'echospline-cnn.mjs', 'spline-cnn-gpu.mjs', 'spline-cnn-range.mjs', 'models/spline-cnn-fast.mjs', 'models/kernels.mjs', 'statistics.mjs', 'reflection-diagnostics.mjs', 'provenance.json', 'reference/octave/fixtures.json', 'offline.bundle.js', 'style.css'])
    assert.ok(existsSync(new URL(`drf/${path}`, output)), `Dynamic runtime asset: ${path}`);
  for (const path of ['index.html', 'legacy.html', 'legacy/index.html', 'legacy/legacy.html', 'legacy/surf/app.mjs', 'legacy/surf/engine.worker.mjs', 'legacy/tests', 'surf/app.mjs', 'surf/engine.worker.mjs', 'tests', 'README.md', 'drf/evaluate.mjs', 'drf/models/spline-cnn.mjs', 'preview', 'design-preview', 'drf-design-preview.html', 'preview-cache', 'preview-evidence', 'node_modules', '.git', 'tools'])
    assert.equal(existsSync(new URL(path, output)), false, path);
  const html = readFileSync(new URL('drf.html', output), 'utf8');
  assert.match(html, /<meta name="echomap-compute" content="browser"\s*\/?>/);
  // Static publication uses isolated browser workers, never a visitor's localhost.
  assert.ok(!html.includes('127.0.0.1'));
  for (const match of html.matchAll(/(?:href|src)=["']([^"'#]+)["']|runtime\.src=['"]([^'"]+)['"]/g)) {
    const reference = match[1] ?? match[2];
    if (/^[a-z]+:/i.test(reference)) continue;
    assert.ok(!reference.startsWith('/'), 'GitHub Pages is served under /corridor-mapper/');
    assert.ok(existsSync(new URL(reference.split('?')[0], output)), `drf.html: ${reference}`);
  }
  assert.ok(!/href="(?:\.\/|index\.html|legacy\.html)"/.test(html));
  for (const path of files) {
    const bytes = readFileSync(new URL(path, output));
    assert.ok(bytes.length > 0, path);
    assert.deepEqual(bytes, readFileSync(new URL(path, root)), path);
    if (!path.endsWith('.mjs')) continue;
    for (const match of bytes.toString().matchAll(/(?:from\s*|import\s*)['"](\.{1,2}\/[^'"]+)['"]/g))
      assert.ok(existsSync(new URL(match[1].split('?')[0], new URL(path, output))), `${path}: ${match[1]}`);
    for (const match of bytes.toString().matchAll(/new URL\(['"](\.{1,2}\/[^'"]+)['"]/g))
      assert.ok(existsSync(new URL(match[1].split('?')[0], new URL(path, output))), `${path}: ${match[1]}`);
  }
});

test('published workers use consistent versions of the physical acquisition and wall estimators', () => {
  const root=new URL('../../',import.meta.url),read=path=>readFileSync(new URL(path,root),'utf8');
  const entries={
    'drf.html':['app.mjs','offline.bundle.js'],
    'drf/app.mjs':['experiment-settings.mjs','echo-comparison.mjs','sweep.mjs','scenario.mjs','paper-preset.mjs'],
    'drf/experiment-settings.mjs':['scenario.mjs','paper-preset.mjs','near-echo-revision.mjs'],
    'drf/scenario.mjs':['free-route.mjs','layered-forward-route.mjs','paper-preset.mjs'],
    'drf/scenario.worker.mjs':['prepare-scenario.mjs'],
    'drf/prepare-scenario.mjs':['scenario.mjs','truth-cache.mjs'],
    'drf/layered-forward-route.mjs':['paper-preset.mjs'],
    'drf/run.worker.mjs':['method-client.mjs','run-engine.mjs','compare.worker.mjs','field.worker.mjs'],
    'drf/device-benchmark.mjs':['method-client.mjs','compare.worker.mjs'],
    'drf/run-engine.mjs':['experiment-settings.mjs','echo-comparison.mjs'],
    'drf/compare.worker.mjs':['echo-comparison.mjs'],
    'drf/sweep.mjs':['experiment-settings.mjs','echo-comparison.mjs','sweep.worker.mjs'],
    'drf/sweep.worker.mjs':['sweep.mjs'],
    'drf/geometry-slam.mjs':['geometry-weights.mjs','free-slam.mjs','right-methods.mjs'],
    'drf/free-slam.mjs':['slam-range-only.mjs','slam-echo-only.mjs'],
    'drf/echo-comparison.mjs':['geometry-slam.mjs','free-slam.mjs','upper-trained/index.mjs','paper-preset.mjs','model-runtime.mjs','echospline-cnn.mjs','echospline.mjs','spline-gpu.mjs','echoarc-cnn.mjs','spline-cnn-gpu.mjs'],
    'drf/upper-trained/index.mjs':['general/spaced-direct/receiver.mjs','general/spaced-direct/independent/index.mjs','general/independent-echo/receiver.mjs'],
    'drf/spline-cnn-gpu.mjs':['arc-gpu.mjs'],
    'drf/echoarc-cnn.mjs':['arc-gpu.mjs'],
    'drf/arc-gpu.mjs':['arc-gpu-norm.mjs'],
    'drf/arc-gpu-norm.mjs':['arc-gpu-math.mjs'],
  };
  const versions=new Map();
  for(const [path,targets] of Object.entries(entries)){
    const source=read(path);
    for(const target of targets){
      const specifiers=[...source.matchAll(/['"](?:drf|\.)\/([^'"]+)['"]/g)].map(match=>match[1]);
      const references=specifiers.filter(ref=>ref.split('?')[0]===target);
      assert.ok(references.length,`${path} must load ${target}`);
      for(const ref of references){
        const version=new URL(ref,root).searchParams.get('v');
        assert.ok(version,`${path} must version ${target}`);
        assert.equal(version,versions.get(target)??version,`${target} is loaded with conflicting versions`);
        versions.set(target,version);
      }
    }
  }
  const app=read('drf/app.mjs');
  const release=versions.get('app.mjs');
  for(const module of ['offline.bundle.js','free-route.mjs','free-slam.mjs','slam-range-only.mjs','slam-echo-only.mjs','scenario.mjs','paper-preset.mjs','layered-forward-route.mjs','truth-cache.mjs','experiment-settings.mjs','upper-trained/index.mjs','general/spaced-direct/receiver.mjs','general/spaced-direct/independent/index.mjs','general/independent-echo/receiver.mjs','compare.worker.mjs','sweep.worker.mjs'])assert.equal(versions.get(module),release,module);
  assert.ok(app.includes("const revision = '"+release+"';"));
  assert.ok(app.includes('./${name}.worker.mjs?v=${revision}'), 'dynamic worker entry is versioned');
});
