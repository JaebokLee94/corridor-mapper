import { readFileSync, readdirSync } from 'node:fs';
// Only inference modules belong in the two fitted SLAM directories.
function inferenceModules(directory){
  return readdirSync(new URL('../'+directory+'/',import.meta.url),{withFileTypes:true}).flatMap(e=>
    e.isDirectory()?inferenceModules(directory+'/'+e.name):e.isFile()&&e.name.endsWith('.mjs')?[directory+'/'+e.name]:[]);
}
const originalCacheFiles = ['drf/prepare-scenario.mjs', 'drf/truth-cache.mjs', 'drf/run-preloader.mjs', 'assets/truth-cache/manifest.json'];
const truthBank = JSON.parse(readFileSync(new URL('../assets/truth-cache/manifest.json', import.meta.url), 'utf8'));
originalCacheFiles.push(...truthBank.entries.map(entry => `assets/truth-cache/${entry.file}`));

// Only public viewer dependencies belong in the shared-site artifact.
const originalDiagnosticFiles = ['diagnostic-ui.mjs', 'diagnostic-profile.mjs', 'sweep-export.mjs'].map(path => `drf/${path}`);
const originalMathFiles = ['latex-LICENSE.txt', 'latex.mjs', 'latex-assets.mjs', 'dom-math.mjs', 'render-math.mjs'].map(path => `drf/${path}`);
const originalComputeFiles = ['drf/live-dgx-heading.mjs','drf/experiment-settings.mjs','drf/echospline.mjs','drf/common-tangent.mjs','drf/echospline-slam.mjs','drf/trajectory-domain.mjs','drf/spline-gpu.mjs','drf/echo-comparison.mjs','drf/paper-preset.mjs','drf/public-measure.mjs','drf/field-reuse.mjs', 'drf/pspt-curvature.mjs', 'drf/pspt-recovery.mjs'];
const rangeRecoveryRuntime = ['initial-heading-motion','report-refinement','cooperative-filter','ellipse-clusters','remap','sparse-map-path','sparse-wall-weights','direct-survey','metric-survey','survey-student','survey-shape','survey-teacher','survey-weights','survey-motion-weights','profile-map','fuse-curves','profile-weights','context-posterior','context-weights','recovery-pose','causal-refinement','sequence-gate','gauge-head','decode-slam-weights',
  'rigid-motion','direct-rigid','harmonic-motion','echo-harmonic','direct-harmonic','echo-base','echo-generic','echo-refine','echo-gate','direct-base','direct-generic','direct-refine','direct-gate','direct-orientation'];

export const runtimeFiles = [
  ...inferenceModules('drf/echo-vehicle-selection'),
  'drf/drive-height.mjs','drf/drive-sensors.mjs','drf/drive-slam.mjs',
  'drf/direct-bank.mjs',
  'drf/echo-multiplicity.mjs','drf/compact-wall.mjs','drf/echo-pair-selection/upper-map-policy.mjs','drf/echo-pair-selection/upper-pair-configure.mjs','drf/echo-pair-selection/upper-pair-info.mjs','drf/echo-pair-selection/upper-pair-options.mjs','drf/echo-pair-selection/upper-pair-subsets.mjs','drf/echo-pair-selection/upper-pair-thin.mjs','drf/echo-pair-selection/upper-pair-weights.mjs','drf/echo-pair-selection/upper-selector.mjs','drf/known-spline-policy.mjs','drf/known-spline.mjs','drf/models/temporal-gat.mjs','drf/models/wmp-patch-20261208.mjs','drf/temporal-gat-gpu.mjs','drf/temporal-gat.mjs','drf/upper-map-revision.mjs','drf/upper-wmp-evidence.mjs','drf/upper-wmp.mjs',
  'drf/models/wide-map.mjs','drf/wide-motion.mjs','drf/wide-motion-weights.mjs',
  'drf/direct-motion.mjs','drf/direct-motion-weights.mjs',
  'drf/echo-register.mjs','drf/echo-register-weights.mjs','drf/echo-window-weights.mjs',
  'drf/echo-hypotheses.mjs','drf/echo-hypotheses-weights.mjs',
  'drf/free-route.mjs','drf/free-slam.mjs','drf/geometry-slam.mjs','drf/ap-slam.mjs','drf/direct-ap-weights.mjs','drf/direct-ap-single-weights.mjs','drf/ap-ranges.mjs','drf/geometry-weights.mjs','drf/wall-matching.mjs','drf/layered-forward-route.mjs','drf/upper-route-revision.mjs','drf/near-direct-revision.mjs','drf/near-echo-revision.mjs','drf/echo-pair-selection/models-wall100.mjs','drf/gat-100m.mjs','drf/gat-wall-consensus.mjs','drf/general-forward-route.mjs','drf/map-calibration.mjs','drf/models/wall100-calibration.mjs','drf/models/wall100-revised-upper.mjs','drf/models/upper-route-fit-v3.mjs',
  'drf/range-recovery/forward-motion.mjs',...inferenceModules('drf/upper-trained/general'),
  ...inferenceModules('drf/models').filter(p=>p.startsWith('drf/models/gat100-')),
  'drf/upper-forward-route.mjs','drf/upper-varied-route.mjs','drf/upper-trained/index.mjs','drf/slam-wall-continuity.mjs',
  ...['direct-config','features','motion-512-18','motion-512-29','region-512-31','receiver','runtime','selected','upper-direct','upper-wall','wall-weights'].map(f=>'drf/upper-trained/direct/'+f+'.mjs'),
  ...['base_mixture','base_regional','mixture-decode','motion-512-18','rates-512-41','rates','region-512-83','upper-direct'].map(f=>'drf/upper-trained/forward/direct/'+f+'.mjs'),
  ...['hough-decode','hough','motion','plane','receiver','regional','wall'].map(f=>'drf/upper-trained/nodirect/'+f+'.mjs'),
  ...['motion','motion-weights','receiver','wall','wall-weights'].map(f=>'drf/upper-trained/forward/nodirect/'+f+'.mjs'),
  ...['joint-range-recovery','slam-prefix-map','soft-range-bundle','association-bp','paired-association-map'].map(f=>'drf/'+f+'.mjs'),
  'drf/range-recovery-policy.mjs',
  ...rangeRecoveryRuntime.map(name=>'drf/range-recovery/'+name+'.mjs'),
  ...['compute-device','device-benchmark','gat-gpu'].map(f=>'drf/'+f+'.mjs'),
  ...['right-methods','method-label','range-assignment','partial-range-assignment','echospline-spatial','slam-range-profile','slam-map','slam-direct-ranges','slam-measurements','slam-echo-only','slam-range-only','echo-tangent-map','echo-pose-features','echo-pose-model','models/echo-pose','direct-pose-features','direct-pose-model','models/direct-pose','slam-odometry','slam-wall','models/slam-spatial','order-statistic','model-runtime','echospline-cnn','spline-cnn-range','spline-cnn-gpu','models/spline-cnn-fast','echoarc-cnn','arc-gpu','arc-gpu-norm','arc-gpu-math','gat-gpr','echospline-gbdt','models/arc','models/gbdt','models/cnn-spatial-residual','models/gat','models/kernels'].map(f=>'drf/'+f+'.mjs'),
  ...['candidates','choose','models','models-five','models-20261204','policy','selector'].map(f=>'drf/echo-pair-selection/'+f+'.mjs'),
  'drf/models/LICENSE.txt',
  ...originalMathFiles, ...originalDiagnosticFiles, ...originalCacheFiles, ...originalComputeFiles,
  'drf.html', 'legacy/wall_metrics.js', 'legacy/surf/map.mjs', 'legacy/surf/exports.mjs',
  'favicon.ico', 'assets/echomap-icon.svg', 'assets/echomap-icon-32.png', 'assets/echomap-touch-icon.png',
  ...[
    'app.mjs', 'method-client.mjs', 'server-client.mjs', 'simulation-codec.mjs', 'display-field.mjs', 'viewport-readout.mjs', 'run.worker.mjs', 'run-engine.mjs', 'baseline.mjs', 'comparison.mjs', 'legacy-run-protocol.mjs', 'compare.worker.mjs', 'diffuse.mjs', 'eval.worker.mjs', 'statistics.mjs', 'reflection-diagnostics.mjs', 'field.mjs',
    'field.worker.mjs', 'pspt.worker.mjs', 'pspt.mjs', 'pspt-math.mjs', 'wall-bridges.mjs', 'wall-extent.mjs', 'bridge-evidence.mjs', 'bridge-curves.mjs', 'centre-spline.mjs', 'checked-centre.mjs', 'interpolation-panel.mjs', 'pspt-ridges.mjs', 'pspt-evaluate.mjs', 'offline.bundle.js', 'poly.mjs', 'provenance.json',
    'reference/octave/fixtures.json', 'render.mjs', 'rng.mjs', 'scenario.mjs',
    'scenario.worker.mjs', 'specular.mjs', 'style.css', 'sweep.mjs',
    'sweep.worker.mjs', 'wall.mjs', 'wire.mjs',
  ].map(path => `drf/${path}`),
];
