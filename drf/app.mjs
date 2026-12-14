import {apLayouts,apLabel,apPlans,liveAPMode} from './ap-ranges.mjs?v=20261214-drive';
import {usesAP} from './slam-measurements.mjs?v=20261214-drive';
import {upperRouteRevision,upperEstimatorRevision} from './upper-route-revision.mjs?v=20261208-echo-lateral';
import {nearDirectRevision} from './near-direct-revision.mjs?v=20261208-echo-lateral';
import { slamMapFrame, slamMapBounds } from './slam-map.mjs?v=20261214-drive';
import {spatialInitializer} from './echospline-spatial.mjs?v=20261204-derived';
import { comparisonLane, simulatorPageSettings as normalizeInput } from './experiment-settings.mjs?v=20261214-drive&vehicle=1&bank=8&accuracy=20261212-route-menu&pose=echo-gru1&wall=reflectors1&spline=consensus1';
import { renderInterpolationPanel, interpolationResult } from './interpolation-panel.mjs?v=20261214-drive';
import { PAPER_DOMAIN, PAPER_SETTINGS, closeFleetMotionRevision } from './paper-preset.mjs?v=20261214-drive';
import { wallXRange } from './wall-extent.mjs';
import { renderMath } from './latex.mjs';
import { setMathText } from './dom-math.mjs';
import { createDiagnosticView } from './diagnostic-ui.mjs?v=20261207-upper-forward';
import { sweepCsv } from './sweep-export.mjs?v=20261214-drive';
import { DEFAULT_INPUT, createSceneGeometry } from './scenario.mjs?v=20261214-drive';
import { percentile } from './statistics.mjs';
import { psptSnapshotCsv } from './pspt-evaluate.mjs?v=20261209-shared-compute';
import { fitMethodLabel,setMethodLabel } from './method-label.mjs?v=20261214-drive';
import { rightMethods, slamVariantName, geometrySlamRevision, driveSlamRevision, freeSlamRevision, isFreeSlam, recordedMethodName, isDirectPredictRecord, activeRightMethods, canonicalRightMethod, isSplineSlam, slamAlgorithmRevision, generalForwardRevision, upperTrainedRevision, upperForwardRevision, upperSlamRevision, layeredSlamMode, usesUpperTrainedSlam } from './right-methods.mjs?v=20261214-drive&vehicle=1&geom=2';
import { echoProtocol } from './echo-comparison.mjs?v=20261214-drive&vehicle=1&bank=8&accuracy=dec8-fit-v2&pose=echo-gru1&wall=reflectors1&spline=consensus1';
import { METHOD_PROTOCOL } from './comparison.mjs?v=20261204-surveyed-fleet';
import { LEGACY_RUN_PROTOCOL } from './legacy-run-protocol.mjs';
import { startSweep, parseValues, sweepJobs, aggregateRuns } from './sweep.mjs?v=20261214-drive&vehicle=1&accuracy=dec8-fit-v2&pose=echo-gru1&wall=reflectors1&spline=consensus1';
import { DrfMap, linkMapCameras, drawComparisonHistory, drawSweep, drawHistogram, drawProfile, drawCounts, sweepPng } from './render.mjs?v=20261214-drive&rmse=2&fieldFit=1';
import { createViewportReadout } from './viewport-readout.mjs?v=20261127-field-prefetch';
import { download, png300dpi } from '../surf/exports.mjs';
import { connectComputeServer, createServerRunWorker, startServerSweep } from './server-client.mjs?v=20261128-viewport-field';
import { startDeviceBenchmark, benchmarkCases, benchmarkMethods, benchmarkDisplayRows } from './device-benchmark.mjs?v=20261214-drive&vehicle=1&accuracy=dec8-fit-v2&pose=echo-gru1&wall=reflectors1&spline=consensus1';
import { createRunPreloader } from './run-preloader.mjs?v=20261214-drive';

renderMath();
const $ = id => document.getElementById(id), form = $('settings');
const state = { mode: 'idle', protocol: null, scenario: null, grid: null, frames: [], evaluations: [], selected: 0, next: 0, generatedSnapshots: 0, measurementTotal: 0,
  busy: false, replay: false, frameTimes: [], lastFrameAt: 0, replayPosition: 0, replayAt: 0,
  generation: 0, workers: [], sweep: null, sweepRuns: [], valid: false, followLive: true, method: 'compare' };
let runWorker, evalWorker, hoverWorker, diagnosticWorker, hoverTimer, hoverGeneration = 0, replayFrame = 0, reference = [], provenance = {};
const runPreloader = createRunPreloader({ createWorker: () => createLocalWorker('run') });
function renderThresholdProtocol(protocol = echoProtocol()) {
  if(protocol.echoSpline){
    const describe=method=>{
      const p=method.parameters??{};
      if(method.id==='echoSpline' || method.name==='EchoSpline')
        return `EchoSpline uses ${p.radiusFrames?'upper tangents with ':''}${p.knotSpacingM} m knots and ${p.supportDistanceM==null?'one measured observation interval':p.supportDistanceM+' m'} of support reach.`;
      if(!method.id || method.id==='wmp')
        return Number.isFinite(method.threshold) ? `WM-P uses the fixed selection threshold ${method.threshold.toFixed(4)}.` : 'WM-P uses pair tracking.';
      const info=method.description?method:rightMethods[method.id]??method;
      const stride=method.mapUpdateStride,weight=method.residualWeight;
      const cadence=stride>1 ? (method.warmupFrames>0 ? ` The first ${method.warmupFrames} maps update every snapshot, then every ${stride} snapshots and at the final snapshot.` : ` Maps update every ${stride} snapshots and at the final snapshot.`) : '';
      const blend=weight==null?'':` The fitted physics map receives ${weight} of the CNN residual.`;
      const pose=!p.poseSteps?'':` Up to ${p.poseSteps} pose refinements per map update.`;
      let description=info.description??info.name;
      if(method.id==='spline-slam' && !['starts-and-echoes','starts-echoes-ap'].includes(p.poseInputs)){
        description=p.knownStartVehicles==='all'
          ? 'This recorded run used every surveyed start and measured displacements throughout the run.'
          : 'This recorded run estimated the other starts from V1’s start, measured displacements and reflected ranges.';
      }
      if(method.id==='spline-slam-range' && p.poseInputs!=='anchor-echoes-and-direct-ranges')
        description='This recorded run used V1’s surveyed start, measured displacements, echoes and direct distances.';
      return description+cadence+blend+pose+(method.training && method.training!=='None'?' '+method.training+'.':'');
    };
    $('thresholdDetails').textContent=[...new Set([protocol.echoSpline,protocol.guarded].map(describe))].join(' ');
    return;
  }
  const { guarded, baseline } = protocol;
  const refinement = guarded.refinement === 'shared-pose'
    ? 'Candidate refinement accounts for shared vehicle position error.'
    : guarded.refinement === 'independent-pairs' ? 'Candidate refinement treats pair errors independently.' : 'Candidate refinement is not specified in this run metadata.';
  const clustering = guarded.clustering === 'bounded-span'
    ? 'Each echo cluster is limited to the existing distance gate.'
    : guarded.clustering === 'single-link' ? 'Echo clusters use single-link distance grouping.' : 'Echo clustering is not specified in this run metadata.';
  const params = guarded.parameters;
  const model = params ? `WM-P starts with ${2*params.ell} m fragments, uses a missed-detection probability of ${params.p_miss} and checks candidates within ${params.max_range} m. ` : '';
  $('thresholdDetails').textContent = `Fixed log-score thresholds: WM-P ${guarded.threshold}; WM-F ${baseline.threshold}. ${model}${baseline.thresholdStatus ? baseline.thresholdStatus+' ' : ''}${refinement} ${clustering} ${guarded.thresholdStatus ?? 'These development thresholds are not certified.'}`;
}
renderThresholdProtocol();
const fmt = (v, places = 3) => typeof v !== 'number' ? '—' : Number.isFinite(v) ? v.toFixed(places) : v === Infinity ? 'Failed (∞)' : v === -Infinity ? 'Failed (−∞)' : 'Failed (NaN)';
// Keep the full message in the tooltip when the single status line is truncated.
const notice = text => {
  state.notice = text;
  if (document.hidden) return;
  $('status').textContent = text; $('status').title = text;
};
function installSidebarControls() {
  const sidebar = $('experimentSidebar'), workspace = $('workspace'), toggle = $('sidebarToggle'),
    controls = $('sidebarControls'), quickRun = $('sidebarRunButton'), run = $('runButton'),
    pause = $('pauseButton'), progressTrack = $('runProgressTrack');
  function setExpanded(expanded) {
    const focusWasInside = sidebar.contains(document.activeElement);
    const focusWasInControls = controls.contains(document.activeElement);
    // Dock in the visible heading before hiding the panel; no empty control column.
    (expanded ? $('experimentTitle') : $('workbenchTitle')).prepend(controls);
    // Reuse the live progress elements so both stages retain their current values.
    (expanded ? $('runSection') : controls).append(progressTrack);
    sidebar.hidden = !expanded;
    workspace.dataset.sidebar = expanded ? 'expanded' : 'collapsed';
    toggle.setAttribute('aria-expanded', String(expanded));
    const label = `${expanded ? 'Hide' : 'Show'} experiment controls`;
    toggle.setAttribute('aria-label', label); toggle.title = label;
    quickRun.hidden = expanded;
    if (focusWasInControls || (!expanded && focusWasInside)) toggle.focus();
    // Resize existing plots without resetting cameras, settings or computation.
    window.dispatchEvent(new Event('resize'));
  }
  const currentAction = () => ['running', 'paused'].includes(document.body.dataset.state) ? pause : run;
  const syncRun = () => {
    const action = currentAction(), label = action === pause ? pause.textContent : 'Run';
    quickRun.disabled = action.disabled;
    $('sidebarRunLabel').textContent = label;
    $('sidebarRunIcon').setAttribute('d', label === 'Pause' ? 'M6 5h4v14H6zM14 5h4v14h-4z' : 'm8 5 11 7-11 7z');
    quickRun.setAttribute('aria-label', `${label} comparison`);
    quickRun.title = `${label} comparison`;
  };
  toggle.addEventListener('click', () => setExpanded(sidebar.hidden));
  quickRun.addEventListener('click', () => {
    const action = currentAction();
    if (action.disabled) return;
    if (action === run && !form.checkValidity()) { form.reportValidity(); return; }
    action.click();
    syncRun();
  });
  const observer = new MutationObserver(syncRun);
  observer.observe(run, { attributes: true, attributeFilter: ['disabled'] });
  observer.observe(pause, { attributes: true, attributeFilter: ['disabled'], childList: true, characterData: true, subtree: true });
  observer.observe(document.body, { attributes: true, attributeFilter: ['data-state'] });
  syncRun();
  form.addEventListener('invalid', event => {
    for (let node = event.target.parentElement; node && node !== sidebar; node = node.parentElement)
      if (node.tagName === 'DETAILS') node.open = true;
    setExpanded(true);
  }, true);
}
function fillSettings(input) {
  // Keep one source for the choices. Each select owns its selection and form value.
  const left=$('leftMethod');
  if(left.options.length===1)for(const choice of $('rightMethod').options){
    if(choice.value==='echoSpline')continue;
    const option=new Option(choice.text,choice.value);
    option.hidden=choice.hidden;
    if(choice.title)option.title=choice.title;
    if(choice.id)option.id='left-'+choice.id;
    left.add(option);
  }
  state.unshownSettings={};
  const saved=state.scenario?.input===input && state.protocol?.echoSpline;
  if(input.scene===PAPER_SETTINGS.scene)input={...input,scene:'layered',wallSide:'upper',route:'random'};
  const initializer=input.splineInitializer??(saved && !input.leftMethod?(saved.parameters?.initializer??'range-rate'):spatialInitializer);
  for (const [key, value] of Object.entries({speedProfile:'native',splineInitializer:initializer,echoKnotM:2,echoSupportM:'',echoBackend:'auto',computeDevice:'auto',leftMethod:'echoSpline',rightMethod:'wmp',...input})) {
    const field = form.elements.namedItem(key);
    if(key==='leftMethod' || key==='rightMethod'){
      // Archived results keep their protocol. A subsequent run uses the live receiver.
      const method=['pair-ridge','pair-gbdt'].includes(value)?'pair-extra-trees':
        value==='spline-slam'?'spline-slam-range':canonicalRightMethod(value);
      const variant=key==='leftMethod'?input.leftSlamVariant:input.slamVariant;
      field.value=method==='spline-slam-range' && variant==='motion' ? method+':motion' : method;
      continue;
    }
    if(['trajectory','leftSlamVariant','slamVariant','slamModel','slamInitialHeading','slamForwardOnly','directBank','directPredict'].includes(key))continue;
    if (field) field.type === 'checkbox' ? field.checked = value : field.value = String(value);
    else state.unshownSettings[key]=value;
  }
  // A saved Geometry run without an AP mode used no APs.
  if([$('leftMethod').value,$('rightMethod').value].includes('spline-slam-range')){
    const mode=liveAPMode(input.apMode);
    state.apSelection=mode==='single'||mode==='shadow'?mode:'off';
  }
  // Both archived random routes share the same label but retain their recorded geometry.
  if(input.wallSide==='upper' && !input.route)state.unshownSettings.route='random';
  $('wallConfiguration').value = input.wallSide==='upper' ? (input.route==='straight'?'upper-straight':'upper-free') : input.wallSide;
  updateSpeedControl();
  updateSlamControl();
  $('wallGapNote').hidden = input.wallSide !== 'both';
  if (!state.protocol) renderThresholdProtocol(echoProtocol({...input,rightMethod:canonicalRightMethod(input.rightMethod)}));
}
function updateSlamControl(event) {
  const menus=[$('rightMethod'),$('leftMethod')],field=form.elements.apMode;
  const {route,routeRevision,freeRouteRevision}=state.unshownSettings;
  // A shared link or a saved run can leave the fleet size outside the policy's domain.
  const adaptive=form.elements.wallSide.value==='upper' && Number(form.elements.vehicles.value)===10;
  for(const menu of [...menus,$('deviceBenchmarkMethods')]){
    const option=menu.querySelector('[value="vehicle-adaptive"]');
    if(!option)continue;
    option.disabled=!adaptive;
    option.textContent=adaptive?'EchoSpline-Adaptive (5 of 10 vehicles)':'EchoSpline-Adaptive (requires upper wall and 10 vehicles)';
    if(!adaptive && menu.value===option.value && event?.type!=='input'){
      menu.value=menu.id==='deviceBenchmarkMethods'?'selected':'echoSpline';
      if(event)notice('EchoSpline-Adaptive requires an upper wall and 10 vehicles. Selection reset.');
    }
  }
  const eligible=(route==='straight' || route==='free' && (!routeRevision || freeRouteRevision))
    && [3,10].includes(Number(form.elements.vehicles.value)) && Number(form.elements.snapshots.value)===100;
  const enabled=eligible && menus.some(menu=>menu.value==='spline-slam-range');
  $('apModeField').hidden=!enabled;
  field.disabled=!enabled;
  if(event?.target===field && enabled)state.apSelection=field.value;
  const mode=state.apSelection??'single';
  if(enabled)field.value=mode;
  // Show what selecting Geometry would run, even before either map uses SLAM.
  const ap=eligible && mode!=='off'?apLabel(mode):'';
  const name=slamVariantName('spline-slam-range','geometry',ap);
  for(const menu of menus){
    const option=menu.querySelector('[value="spline-slam-range"]');
    if(option && option.textContent!==name)option.textContent=name;
  }
  // The benchmark uses the right SLAM choice first, then the left.
  const choice=menus.find(menu=>menu.value.split(':')[0]==='spline-slam-range');
  const variant=choice?.value.split(':')[1]??'geometry';
  for(const option of $('deviceBenchmarkMethods').options){
    if(isSplineSlam(option.value))option.textContent=slamVariantName(option.value,variant,enabled?ap:'');
  }
}
function updateSpeedControl() {
  const upper=$('wallConfiguration').value.startsWith('upper');
  $('speedProfileField').hidden=!upper;
  form.elements.speedProfile.disabled=!upper;
}
function useSelectedRoute() {
  const selected=$('wallConfiguration').value;
  if(selected.startsWith('upper-'))state.unshownSettings.route=selected.slice(6);
  else delete state.unshownSettings.route;
  delete state.unshownSettings.routeRevision;
  delete state.unshownSettings.freeRouteRevision;
  updateSlamControl();
}
function sceneFormInput() {
  const values = Object.fromEntries(new FormData(form)); values.specular = form.elements.namedItem('specular').checked;
  // Each menu encodes an estimator and an optional SLAM variant.
  if(values.leftMethod==='echoSpline')delete values.leftMethod;
  else if(values.leftMethod)[values.leftMethod,values.leftSlamVariant]=values.leftMethod.split(':');
  if(values.rightMethod)[values.rightMethod,values.slamVariant]=values.rightMethod.split(':');
  return normalizeInput({...state.unshownSettings,...values});
}
function settings() {
  if (Number(form.elements.namedItem('sigmaD').value) === 0) throw new Error('Both methods require a range standard deviation greater than zero. Zero range noise can make the joint pose update singular.');
  if (!form.reportValidity()) throw new Error('Check the input values and their allowed ranges.');
  return sceneFormInput();
}
function createLocalWorker(name) {
  const revision = '20261214-drive';
  return globalThis.__drfOffline?.worker(name) ?? new Worker(new URL(`./${name}.worker.mjs?v=${revision}&vehicle=1&bank=8&accuracy=dec8-fit-v2&pose=echo-gru1&wall=reflectors1&spline=consensus1`, import.meta.url), { type: 'module' });
}
function warmSelectedInput(input) {
  // Download/decode one selected raw bank record, never generate measurements or
  // start a run. Local Node computation already reads this bank from disk.
  if (globalThis.__drfOffline || useComputeServer
    || ['running', 'paused'].includes(state.mode) || state.sweep || state.deviceBenchmark) return;
  if (!form.checkValidity()) { runPreloader.dispose(); return; }
  try { runPreloader.schedule(input ?? settings()); } catch { runPreloader.dispose(); }
}
function createWorker(name, options = {}) {
  if (name === 'run' && state.server && (options.resumeId || supportsServerRun(options.input))) return createServerRunWorker(state.server, options);
  if (name === 'run') return runPreloader.take(options.input) ?? createLocalWorker(name);
  return createLocalWorker(name);
}
function makeWorker(name, onProgress = () => {}, {track=true} = {}) {
  const worker = createWorker(name), pending = new Map(); let id = 0, stopped = false;
  worker.onmessage = ({ data }) => {
    if (data.type === 'progress') { onProgress(data); return; }
    const request = pending.get(data.requestId); if (!request) return;
    pending.delete(data.requestId);
    data.type === 'error' ? request.reject(new Error(data.message ?? data.error)) : request.resolve(data);
  };
  worker.onerror = event => { for (const p of pending.values()) p.reject(new Error(event.message)); pending.clear(); };
  const handle = { request(message) { return new Promise((resolve, reject) => {
    if (stopped) { reject(new Error('Cancelled')); return; }
    const requestId = ++id; pending.set(requestId, { resolve, reject }); worker.postMessage({ ...message, requestId });
  }); }, stop() { stopped = true; worker.terminate(); for (const p of pending.values()) p.reject(new Error('Cancelled')); pending.clear(); } };
  if (track) state.workers.push(handle);
  return handle;
}
function stopReplay() {
  cancelAnimationFrame(replayFrame); replayFrame = 0; state.replay = false;
  for (const id of ['replayButton', 'completedReplayButton']) if ($(id)) $(id).textContent = 'Replay';
}
function controls() {
  // Result receipt updates state even when hidden. Rebuild controls once when
  // the tab returns, rather than mutating every input/select for every snapshot.
  if (document.hidden) return;
  const active = ['running', 'paused'].includes(state.mode), sweeping = !!state.sweep || !!state.deviceBenchmark, preparing = active && !state.scenario;
  const completed = state.mode === 'done' && state.valid && state.frames.length > 0;
  $('runButton').disabled = active || sweeping || !!state.connecting;
  $('newMapRun').disabled = $('runButton').disabled;
  $('pauseButton').disabled = !active || preparing || !!state.pendingCommand;
  $('pauseButton').textContent = state.mode === 'paused' ? 'Resume' : 'Pause';
  $('stepButton').disabled = preparing || state.busy || state.mode === 'running' || sweeping || !!state.connecting;
  $('cancelButton').disabled = !active;
  const completedReplay = $('completedReplayButton');
  if (completedReplay) {
    completedReplay.hidden = !completed;
    completedReplay.disabled = !completed || !!state.connecting;
    completedReplay.textContent = state.replay ? 'Stop' : 'Replay';
    $('runButton').textContent = completed ? 'Reset & run' : 'Run comparison';
    $('runButton').title = completed ? 'Clear previous results and run with the current settings' : 'Run comparison';
    $('runActions').dataset.mode = completed ? 'complete' : active ? 'active' : 'idle';
  }
  const runActions = ['runButton', 'pauseButton', 'stepButton', 'cancelButton', 'completedReplayButton'].map($).filter(Boolean);
  const focusedAction = runActions.find(button => button === document.activeElement);
  for (const button of runActions) button.hidden = button === completedReplay ? !completed : button === $('runButton') ? active : !active;
  if (focusedAction?.hidden) runActions.find(button => !button.hidden && !button.disabled)?.focus();
  for (const el of form.elements) el.disabled = active || sweeping || (el.name==='apMode' && $('apModeField').hidden)
    || (el.name==='speedProfile' && $('speedProfileField').hidden);
  for (const el of $('sweepSettings').elements) el.disabled = active || sweeping;
  $('sweepButton').disabled = active || sweeping || !!state.connecting; $('sweepCancel').disabled = !state.sweep;
  for (const el of $('deviceBenchmarkSettings')?.elements ?? []) el.disabled = active || sweeping;
  $('deviceBenchmarkRun').disabled = active || sweeping || !!state.connecting;
  $('deviceBenchmarkCancel').disabled = !state.deviceBenchmark;
  $('deviceBenchmarkExport').disabled = !state.deviceBenchmarkResult;
  const savedSweep = state.server?.savedSweep ?? state.server?.job;
  $('loadSavedSweep').hidden = !(savedSweep?.mode === 'sweep' && ['done', 'cancelled'].includes(savedSweep.status) && savedSweep.next > 0);
  $('loadSavedSweep').disabled = active || sweeping || !!state.connecting;
  const liveField = active && state.methodFrames;
  $('timeSlider').max = Math.max(1, liveField ? state.scenario.input.snapshots : state.frames.length);
  $('timeSlider').value = liveField ? state.displayedFieldT ?? 0 : state.selected;
  $('timeSlider').disabled = active || !state.frames.length;
  $('replayButton').disabled = active || !state.frames.length;
  updateRunProgress();
  $('firstSnapshot').disabled = false;
  renderExportControls();
  document.body.dataset.state = state.mode;
  $('runState').textContent = ({idle:'Ready',running:'Computing',paused:'Paused',cancelled:'Partial run',done:'Complete'})[state.mode] ?? 'Stopped';
  const backend=state.scenario?.measurementBackend;
  const source={'public-dgx-cuda':'H200 paths','dgx-cuda':'H200 paths','dgx-cuda-physical':'H200 paths','local-physical-cache':'Saved paths','saved-physical-paths':'Saved paths','dgx-physical-cache':'Saved H200 paths','cpu-fallback':'CPU paths','browser-fallback':'Browser paths',browser:'Browser paths'}[backend];
  if(source) $('runState').textContent += ' · '+source;
  else if (supportsServerRun(state.pendingInput)) $('runState').textContent += ' · Server';
  $('newSeed').disabled = active || sweeping;
}
function supportsServerRun(input) {
  return state.server?.independentMethods && serverSupportsMethod(input);
}
function serverSupportsMethod(input) {
  if(input?.leftMethod || input?.rightMethod==='echoSpline')
    return !!state.server?.selectableMethods && ['echoSpline','guarded'].every(slot=>serverSupportsLane(comparisonLane(input,slot).input));
  return serverSupportsLane(input);
}
function serverSupportsLane(input) {
  if(input?.drivePastEnds && !state.server?.drivePastEnds)return false;
  if(input?.pairFitRevision && state.server?.pairFitRevision!==input.pairFitRevision)return false;
  if(input?.apMode && !state.server?.apModes?.includes(input.apMode))return false;
  if(input?.apMode && input.rightMethod==='spline-slam-range' && state.server?.directAP!==true)return false;
  const free=input?.rightMethod && isFreeSlam(input);
  if(input?.slamVariant==='matching' && !state.server?.wallMatchingRevision)return false;
  const drive=input?.rightMethod==='drive-slam' || input?.rightMethod==='drive-slam-survey';
  if(drive ? state.server?.driveSlamRevision!==driveSlamRevision :
    input?.slamVariant && state.server?.geometrySlamRevision!==geometrySlamRevision)return false;
  if(input?.directBank || (!input?.slamVariant && (free || input?.route==='free') && state.server?.freeSlamRevision!==freeSlamRevision))return false;
  if(input?.echoFitRevision && state.server?.echoFitRevision!==input.echoFitRevision)return false;
  if(input?.echoRegistrationRevision && state.server?.echoRegistrationRevision!==input.echoRegistrationRevision &&
      !state.server?.echoRegistrationRevisions?.includes(input.echoRegistrationRevision))return false;
  if(input?.directMotionRevision && state.server?.directMotionRevision!==input.directMotionRevision)return false;
  if(input?.wideFitRevision && state.server?.wideFitRevision!==input.wideFitRevision)return false;
  if(input?.mapCalibration && state.server?.mapCalibration!==input.mapCalibration)return false;
  if(input?.driveToWallEnd && !state.server?.driveToWallEnd)return false;
  if(input?.driveFromEntrance && !state.server?.driveFromEntrance)return false;
  if(input?.fleetMotionRevision && state.server?.fleetMotionRevision!==input.fleetMotionRevision &&
      !state.server?.fleetMotionRevisions?.includes(input.fleetMotionRevision))return false;
  if(input?.routeRevision && state.server?.routeRevision!==input.routeRevision)return false;
  if(input?.freeRouteRevision && state.server?.freeRouteRevision!==input.freeRouteRevision)return false;
  if(input?.wallLengthM && state.server?.layeredWallLengthM!==input.wallLengthM)return false;
  const method=input?.rightMethod;
  if(!method || method==='echoSpline')return true;
  if(!state.server?.rightMethods?.includes(method))return false;
  if(drive)return !input.apMode;
  if(free || input.slamVariant==='geometry' || input.slamVariant==='matching')return method==='spline-slam'?state.server.slamEchoOnly===true:state.server.slamRangeOnly===true;
  if(input.scene==='layered' && input.wallSide==='upper' && [3,10].includes(input.vehicles) &&
      (input.route==='straight' || input.routeRevision===upperRouteRevision) &&
      ['spline-slam','spline-slam-range','pair-gbdt','pair-extra-trees'].includes(method) &&
      state.server.upperEstimatorRevision!==upperEstimatorRevision)return false;
  if(method==='spline-slam-range' && input.scene==='layered' && input.wallSide==='upper' && [3,10].includes(input.vehicles) &&
      (input.route==='straight' || input.routeRevision===upperRouteRevision) && input.fleetMotionRevision===closeFleetMotionRevision &&
      state.server.nearDirectRevision!==nearDirectRevision)return false;
  if(input.upperMapRevision && state.server.upperMapRevision!==input.upperMapRevision)return false;
  if(input.randomWallReadoutRevision && state.server.randomWallReadoutRevision!==input.randomWallReadoutRevision &&
      !state.server.randomWallReadoutRevisions?.includes(input.randomWallReadoutRevision))return false;
  if(input.randomPoseReadoutRevision && state.server.randomPoseReadoutRevision!==input.randomPoseReadoutRevision)return false;
  if(input.independentPoseRevision && state.server.independentPoseRevision!==input.independentPoseRevision)return false;
  if(input.echoPoseRevision && state.server.nearEchoRevision!==input.echoPoseRevision)return false;
  const revision=upperSlamRevision(input);
  if(input.slamForwardOnly && state.server.generalForwardRevision!==generalForwardRevision)return false;
  if(revision===upperForwardRevision && state.server.upperForwardRevision!==revision)return false;
  if(revision===upperTrainedRevision && state.server.upperTrainedRevision!==revision)return false;
  if((method==='spline-slam' || method==='spline-slam-range') && state.server.slamAlgorithmRevision!==slamAlgorithmRevision)return false;
  if(method==='spline-slam')return state.server.slamEchoOnly===true;
  if(method==='spline-slam-range')return state.server.slamRangeOnly===true && (!input.slamInitialHeading || state.server.slamInitialHeading===true);
  return true;
}
function renderExportControls() {
  const comparison = state.valid && state.frames.length > 0, sweep = state.sweepRuns.length > 0;
  const select = $('exportSourceSelect'), previous = select.value;
  const choices = [...(comparison ? [['comparison', 'Comparison snapshots']] : []), ...(sweep ? [['sweep', 'Parameter sweep']] : [])];
  select.replaceChildren(...(choices.length ? choices : [['', 'Run a comparison or sweep first']]).map(([value, label]) => {
    const option = document.createElement('option'); option.value = value; option.textContent = label; return option;
  }));
  select.value = choices.some(([value]) => value === previous) ? previous : choices[0]?.[0] ?? '';
  select.disabled = !choices.length;
  $('exportJson').disabled = !!state.jsonExportWorker || !comparison && !sweep;
  for (const id of ['exportCsv', 'exportPng']) $(id).disabled = !choices.length;
  const isSweep = select.value === 'sweep';
  $('exportCsvDescription').textContent = isSweep
    ? 'One row per seed and method, with parameters and thresholds. Rates are fractions.'
    : 'One row per snapshot and method, with metrics and thresholds. Rates are fractions.';
  $('exportPngDescription').textContent = isSweep
    ? 'Both sweep recall charts, with the mean and sample standard deviation across seeds.'
    : 'The selected density or contrast field at the current snapshot.';
}
function updateRunProgress() {
  if (document.hidden) return;
  const total = state.measurementTotal || state.scenario?.input.snapshots || state.pendingInput?.snapshots || Number(form.elements.namedItem('snapshots').value || DEFAULT_INPUT.snapshots);
  $('generationProgress').max = total; $('generationProgress').value = state.generatedSnapshots ?? 0;
  $('runProgress').max = total; $('runProgress').value = state.frames.length;
}
function cancel(clear = false) {
  if (state.computeClock) {
    state.computeClock.elapsedMs=computeElapsedMs(null,false);
    state.computeClock.startedAt=null;
  }
  state.generation++; hoverGeneration++; clearTimeout(hoverTimer); stopReplay();
  const generation = state.generation;
  state.viewportReader?.reset();
  state.panBounds=undefined;
  clearTimeout(state.viewportTimer);
  for (const worker of state.workers) {
    const stopped = worker.stop();
    stopped?.catch?.(error => {
      if (state.generation === generation) notice(`Server cancellation was not confirmed: ${error.message}. Reload to reconnect to the job.`);
    });
  }
  state.workers = []; state.pendingCommand = null;
  runWorker = null; evalWorker = null; hoverWorker = null; diagnosticWorker = null;
  diagnosticView.reset();
  state.busy = false; state.mode = clear ? 'idle' : 'cancelled'; state.nextMapPaintAt=undefined;
  if (clear) {
    state.fieldViewBounds=undefined;
    state.pendingInput = null; state.protocol = null; state.scenario = null; state.grid = null; state.frames = []; state.evaluations = []; state.selected = 0; state.next = 0; state.valid = false;
    state.frameTimes = []; state.methodFrames=null; state.joinedComputeMs=null;
    state.computeClock=null;
    state.measurementLabel=''; state.generatedSnapshots = 0; state.measurementTotal = 0;
    state.followLive = true;
    $('mapCanvas').removeAttribute('data-field-hash');
    $('snapshotLabel').title='';
  } else if (state.frames.length && state.scenario) {
    // Preserve inspection of completed prefixes after cancellation; no future wire is supplied.
    hoverWorker = makeWorker('field'); evalWorker = makeWorker('eval');
    evalWorker.request({ type: 'init', scenario: state.scenario, grid: state.grid }).catch(error => { if (error.message !== 'Cancelled') notice(error.message); });
  }
  controls(); renderSelected();
}
async function requestedServerJob(mode, requestedInputs) {
  if (!state.server) return null;
  const config = await connectComputeServer(); state.server = config;
  const job = config.job;
  if (!job || ['done', 'cancelled', 'failed'].includes(job.status)) return null;
  if (!requestedInputs.every(serverSupportsMethod)) return null;
  if (job.mode !== mode) throw new Error(job.mode === 'sweep'
    ? 'A server sweep is already active. Open Analysis tools and press Run sweep to reconnect.'
    : 'A server comparison is already active. Press Run comparison to reconnect.');
  return job;
}
function replaceSeed() {
  const field = form.elements.namedItem('seed');
  const draw = crypto.getRandomValues(new Uint32Array(1))[0];
  const seed = draw === Number(field.value) ? (draw + 1) >>> 0 : draw;
  field.value = String(seed);
  field.dispatchEvent(new Event('change'));
}
function randomizeWallGeometry(input) {
  const ruggedBands = { sigmaM:[9,12], deltaM:[4,10], sigmaDGeometry:[2.4,3], deltaD:[1,2] };
  const mix = [input.leftMethod,input.rightMethod].some(id=>id==='spline-cnn' || id==='spline-cnn-fast') && ['paper-upper','layered'].includes(input.scene);
  const rugged = mix && Math.random() < .5;
  let withinRuggedBands = true;
  for (const [name, [low, high]] of Object.entries(ruggedBands)) {
    const field = form.elements.namedItem(name), step = Number(field.step);
    let min = Number(field.min), max = Number(field.max), draw = Math.random();
    if (rugged) {
      min = low; max = high;
    } else {
      // Keep the two classes disjoint when all three preceding draws fall in the rugged bands.
      if (mix && withinRuggedBands && name === 'deltaD') min = high + step;
      if (name === 'sigmaM') draw = Math.max(draw, Math.random());
      if (name === 'deltaM') {
        // Preserve the single-wall preset’s distribution of bend spacing.
        const samples = input.scene === 'layered' && input.wallSide !== 'both' ? 7 : 5;
        for (let i = 1; i < samples; i++) draw = Math.min(draw, Math.random());
      }
    }
    const count = Math.round((max - min) / step) + 1, previous = Math.round((field.valueAsNumber - min) / step);
    const skip = previous >= 0 && previous < count;
    const pick = Math.floor(draw * (count - Number(skip)));
    field.value = String(min);
    field.stepUp(skip && pick >= previous ? pick + 1 : pick);
    input[name] = field.valueAsNumber;
    withinRuggedBands &&= input[name] >= low && input[name] <= high;
  }
}
async function prepare({single = false, newMap = false} = {}) {
  if (state.connecting || state.sweep || state.deviceBenchmark || ['running', 'paused'].includes(state.mode)) return;
  let resumeId;
  if (state.server) {
    state.connecting = true; controls();
    try {
      const job = await requestedServerJob('comparison',[settings()]);
      if (job && newMap) { notice('A comparison is already active. Press Run comparison to reconnect.'); return; }
      if (job) { resumeId = job.id; fillSettings(job.input); }
    } catch (error) { notice(error.message); return; }
    finally { state.connecting = false; controls(); }
  }
  try {
    let input = settings();
    if (newMap) {
      replaceSeed();
      input = settings();
      randomizeWallGeometry(input);
    }
    cancel(true); state.pendingInput=input; state.mode = 'running'; state.busy = true;
    const generation = state.generation; controls();
    location.hash = `v1=${encodeURIComponent(JSON.stringify(input))}`;
    notice('Preparing measurements.');
    const worker = createWorker('run', { resumeId, input }); runWorker = worker;
    state.workers.push({ stop: () => worker.terminate(), detach: worker.detach ? () => worker.detach() : null });
    worker.onmessage = ({ data }) => { void receiveRunMessage(data, generation); };
    worker.onerror = event => { if (generation === state.generation) fail(new Error(event.message || 'Could not load the simulation worker. Reload and run again.')); };
    const viewBounds=resumeId ? null : currentHeatmapBounds(true);
    worker.postMessage({ type: 'start', requestId: generation, input, single, ...(viewBounds ? {viewBounds} : {}) });
  } catch (error) { fail(error); }
}
function fail(error) {
  if (error.message === 'Cancelled') return;
  cancel(false); state.valid = false; controls(); notice(`Run stopped: ${error.message}`);
}
// The worker owns the entire run. These notifications never request or acknowledge
// the next snapshot, so delaying the page cannot leave the calculation waiting.
async function receiveRunMessage(data, generation) {
  if (generation !== state.generation || data.requestId !== generation) return;
  try {
    if (data.type === 'error') throw new Error(data.message);
    if (data.type === 'compute-clock') {
      syncComputeClock(data.elapsedMs,data.running); return;
    }
    if (data.type === 'command-error') {
      const previous = state.pendingCommand;
      if (['running', 'paused'].includes(data.job?.status)) {
        state.mode = data.job.status; state.busy = data.job.status === 'running';
      } else if (previous) {
        state.mode = previous.mode; state.busy = previous.busy;
      }
      state.pendingCommand = null; controls();
      notice(`Server command was not confirmed: ${data.message}.${data.recoveryError ? ' Server status is unavailable; reload to reconnect.' : ' Computation has not been cancelled.'}`); return;
    }
    if (data.type === 'connection') {
      if (!data.connected) notice('Reconnecting to the server. The server job continues independently.');
      return;
    }
    if (data.type === 'progress') {
      state.measurementTotal = data.total; state.generatedSnapshots = Math.max(state.generatedSnapshots ?? 0, data.t);
      updateRunProgress(); notice(`${state.measurementLabel || 'Generating measurements'} ${data.t} / ${data.total}`); return;
    }
    if (data.type === 'preparation') {
      state.measurementLabel=({dgx:'H200 measurements', 'local-fallback':'Local measurements', browser:'Browser measurements', measuring:'Applying noise'})[data.phase] || '';
      const label = { dgx:'Preparing measurements on H200…', 'local-fallback':'H200 busy or unavailable. Preparing measurements locally.', browser:'Preparing measurements in this browser.', loading: 'Loading saved paths…', generating: 'Generating wall geometry and measurements.',
        measuring: 'Applying measurement noise…' }[data.phase];
      if (label) notice(label);
      return;
    }
    if (data.type === 'prepared') {
      state.protocol = structuredClone(data.protocol ?? LEGACY_RUN_PROTOCOL);
      renderThresholdProtocol(state.protocol);
      state.scenario = data.scenario; state.grid = data.grid; state.valid = true;
      state.fieldViewBounds=data.viewBounds;
      if (data.viewBounds) updateHeatmapViewport();
      state.measurementTotal = data.scenario.input.snapshots; state.generatedSnapshots = state.measurementTotal;
      if (state.server) {
        fillSettings(data.scenario.input);
        const input={...data.scenario.input};
        if (state.protocol.echoSpline && !input.leftMethod) input.splineInitializer??=state.protocol.echoSpline.parameters?.initializer??'range-rate';
        location.hash = `v1=${encodeURIComponent(JSON.stringify(input))}`;
      }
      // Inspection is separate from the run and cannot hold up its progress.
      hoverWorker = makeWorker('field'); evalWorker = makeWorker('eval');
      void evalWorker.request({ type: 'init', scenario: data.scenario, grid: data.grid }).catch(error => {
        if (generation === state.generation && error.message !== 'Cancelled') notice(error.message);
      });
      controls(); return;
    }
    if(data.type==='method-frame'){
      state.methodFrames??={echoSpline:[],guarded:[]};
      const list=state.methodFrames[data.side];
      if(!list || data.t!==list.length+1)throw new Error('Out-of-order method result');
      const sample={...data,totalMs:(list.at(-1)?.totalMs??0)+data.result.ms};
      const stride=state.protocol?.[data.side]?.mapUpdateStride;
      if (stride && data.t<state.scenario.input.snapshots) {
        const offset=(data.t-1)%stride;
        if (offset) {
          // Place already measured vehicle positions between CNN fits. Keep the actual completion
          // timestamp for timings and never make an available new wall wait for a held snapshot.
          const fit=list[data.t-offset-1], previousFit=list[data.t-offset-stride-1];
          const interval=(fit.at-(previousFit?.at??0))/stride;
          sample.displayAt=Math.max(data.at,fit.at+offset*interval);
        }
      }
      list.push(sample);
      syncComputeClock(Math.max(data.at,state.computeClock?.elapsedMs??0),true);
      updateComparisonStatus();
      scheduleLivePaint();
      return;
    }
    if (data.type === 'field-frame') {
      // A joined frame already owns this grid if the same prefix has reached both estimators.
      if (state.frames[data.t-1]) return;
      const sample=state.methodFrames?.echoSpline[data.t-1];
      if (!sample || data.field?.t!==data.t) throw new Error('Unexpected display field snapshot');
      sample.field=data.field;
      sample.fieldAt=data.at;
      scheduleLivePaint();
      return;
    }
    if (data.type === 'frame') {
      if (data.next !== state.next + 1) throw new Error('Out-of-order simulation result');
      const now = performance.now();
      if(state.methodFrames){
        const pair=Object.entries(state.methodFrames).map(([side,list])=>{
          const sample=list[data.next-1];
          delete sample.field;
          if (side==='echoSpline' && Number.isFinite(data.fieldAt)) sample.fieldAt=data.fieldAt;
          sample.result=data.frame.methods[side];sample.evaluation=data.evaluation.methods[side];
          return sample.at;
        });
        // Slider positions follow complete snapshots. Each map still uses its own completion clock.
        state.frameTimes.push(Math.max(...pair,data.fieldAt ?? 0));
      }else {
        state.frameTimes.push(state.next ? state.frameTimes.at(-1) + (now - state.lastFrameAt) : 0);
        // Older workers only report estimator durations in the joined frame.
        state.joinedComputeMs??={};
        for(const [side,result] of Object.entries(data.frame.methods??{})){
          state.joinedComputeMs[side]=(state.joinedComputeMs[side]??0)+(result?.ms??NaN);
        }
      }
      state.lastFrameAt = now;
      state.frames.push(data.frame); state.evaluations.push(data.evaluation); state.next = data.next;
      if (state.followLive || !state.selected) state.selected = state.frames.length;
      if(state.methodFrames)scheduleLivePaint();
      else renderSelected();
      controls();
      updateComparisonStatus();
      return;
    }
    if (data.type === 'status') {
      state.pendingCommand = null;
      if(data.mode!=='running' && state.computeClock?.startedAt!=null)syncComputeClock(computeElapsedMs(null,false),false);
      state.mode = data.mode; state.busy = data.mode === 'running'; controls();
      if (data.mode === 'paused') {
        notice('Paused after the current snapshot.');
        if (state.nextMapPaintAt!=null) scheduleLivePaint();
      }
      if (data.mode === 'done') {
        const hash = await hashField(state.frames.at(-1));
        if (generation !== state.generation) return;
        $('mapCanvas').dataset.fieldHash = hash;
        const samples=state.methodFrames?.echoSpline;
        if(samples?.length && samples.every(s=>Number.isFinite(s.at) && Number.isFinite(s.fieldAt))){
          const ready=samples.filter(s=>s.fieldAt<=s.at).length;
          $('snapshotLabel').title=`Heatmaps were ready by the ${state.protocol?.echoSpline?.name??'EchoSpline'} update for ${ready} / ${samples.length} snapshots in the original view.`;
        }
        notice(`Complete · ${state.frames.length} snapshots`);
        renderSelected();
      }
    }
  } catch (error) { if (generation === state.generation) fail(error); }
}
function updateComparisonStatus() {
  if (state.mode!=='running') return;
  const total=state.scenario.input.snapshots, joined=state.frames.length;
  const current=list=>list?.at(-1)?.displayAt!=null ? liveMethodFrame(list)?.t??0 : list?.length??joined;
  const left=current(state.methodFrames?.echoSpline),right=current(state.methodFrames?.guarded);
  if (state.methodFrames && left===total && right===total) {
    notice(joined<total ? `Both maps complete · updating measurement fields ${joined} / ${total}` : 'Both maps complete · measurement fields ready');
  } else if (left!==right) {
    const short=name=>name.split(' (')[0].replace(/^EchoSpline-/,'ES-');
    const a=short(state.protocol?.echoSpline?.name??'EchoSpline'),b=short(state.protocol?.guarded?.name??'WM-P');
    notice(`${a===b?'Left':a} ${left}/${total} · ${a===b?'Right':b} ${right}/${total}`);
  } else {
    notice(`Comparing methods ${left} / ${total}`);
  }
}
function scheduleLivePaint() {
  if (!document.hidden && !state.livePaint) {
    state.livePaint = requestAnimationFrame(() => { state.livePaint = 0; renderSelected({framesOnly:true}); });
  }
}
function commandRun(type) {
  if (!runWorker || !state.scenario || !['running', 'paused'].includes(state.mode) || state.pendingCommand) return;
  if (type === 'step' && (state.mode !== 'paused' || state.busy)) return;
  // A manual pause between snapshots is not part of the vehicle's replay time.
  if (type === 'resume' || type === 'step') state.lastFrameAt = performance.now();
  if (state.server) state.pendingCommand = { type, mode: state.mode, busy: state.busy };
  if (type === 'resume') { state.mode = 'running'; state.followLive = true; }
  if (type === 'pause') state.mode = 'paused';
  if (type === 'step') state.followLive = true;
  state.busy = true; controls();
  runWorker.postMessage({ type, requestId: state.generation });
  notice(type === 'pause' ? 'Pausing after the current snapshot.' : 'Computing the next snapshot.');
}
async function hashField(frame) {
  const bytes = new Uint8Array(frame.Dbar.byteLength + frame.betaHat.byteLength);
  bytes.set(new Uint8Array(frame.Dbar.buffer)); bytes.set(new Uint8Array(frame.betaHat.buffer), frame.Dbar.byteLength);
  const digest = await crypto.subtle.digest('SHA-256', bytes);
  return Array.from(new Uint8Array(digest), b => b.toString(16).padStart(2, '0')).join('');
}
const inspect = (point, t) => {
  clearTimeout(hoverTimer); const generation = ++hoverGeneration;
  const frame = point.field ?? state.frames[t - 1] ?? state.methodFrames?.echoSpline[t - 1]?.field;
  const grid = frame?.grid ?? point.grid;
  if (!frame || !grid || !hoverWorker) { $('inspector').textContent = ''; return; }
  const [xmin,xmax,ymin,ymax] = grid.domain ?? [grid.xmin,grid.xmax,grid.ymin,grid.ymax];
  const ix = Math.floor((point.x-xmin)/((xmax-xmin)/grid.nx)), iy = Math.floor((point.y-ymin)/((ymax-ymin)/grid.ny));
  if (ix<0 || ix>=grid.nx || iy<0 || iy>=grid.ny) { $('inspector').textContent = ''; return; }
  const x = grid.x[ix], y = grid.y[iy];
  hoverTimer = setTimeout(async () => {
    if (generation !== hoverGeneration || !hoverWorker) return;
    try {
      const value = await hoverWorker.request({ type: 'prefixInspect', grid, numerical: { band: state.scenario.input.band, perimeter: state.scenario.input.perimeter },
        snapshots: state.scenario.wire.slice(0, frame.t), index: iy*grid.nx+ix, epsilonA: frame.epsilonA });
      if (generation !== hoverGeneration) return;
      let wallDistance = '';
      if ($('showTruth').checked) {
        let distance = Infinity;
        for (const wall of state.scenario.walls) for (const p of wall) distance = Math.min(distance, Math.hypot(x - p[0], y - p[1]));
        wallDistance = ` · Wall-sample distance ${fmt(distance)} m (eval.)`;
      }
      setMathText($('inspector'), [
        `t=${value.t} · (${fmt(x, 2)}, ${fmt(y, 2)}) m · `,
        { tex: 'D' }, ` ${fmt(value.D)} · `, { tex: 'A' }, ` ${fmt(value.A)} [`,
        { tex: String.raw`\mathrm{m}^{-2}` }, '] · ', { tex: 'Q' }, ` ${value.Q} · `,
        { tex: String.raw`\bar{D}` }, ` ${fmt(value.Dbar)} · `,
        { tex: String.raw`\hat{\beta}` }, ` ${fmt(value.betaHat)}${wallDistance}`,
      ]);
    } catch (error) { if (generation === hoverGeneration && error.message !== 'Cancelled') $('inspector').textContent = `Inspection stopped: ${error.message}`; }
  }, 100);
};
const map = new DrfMap($('mapCanvas'),inspect),baselineMap=new DrfMap($('baselineCanvas'),inspect),densityMap=new DrfMap($('densityCanvas'),inspect),contrastMap=new DrfMap($('contrastCanvas'),inspect);
linkMapCameras(map,baselineMap,()=>state.method==='compare');
function currentHeatmapBounds(refresh=false) {
  const panes=[densityMap,contrastMap];
  // Run may have selected a new random wall since the last animation frame.
  if (refresh) for (const pane of panes) pane.paint(pane.canvas,window.devicePixelRatio||1);
  const bounds=panes.map(pane=>pane.visibleBounds).filter(Boolean);
  if (!bounds.length) return null;
  return [Math.min(...bounds.map(b=>b[0])),Math.max(...bounds.map(b=>b[1])),
    Math.min(...bounds.map(b=>b[2])),Math.max(...bounds.map(b=>b[3]))];
}
function updateHeatmapViewport() {
  clearTimeout(state.viewportTimer);
  if (!state.fieldViewBounds || !state.scenario) return;
  state.viewportTimer=setTimeout(()=>{
    const bounds=currentHeatmapBounds(), original=state.fieldViewBounds;
    if (!bounds || !original) return;
    const outside=bounds[0]<original[0] || bounds[1]>original[1] || bounds[2]<original[2] || bounds[3]>original[3];
    state.panBounds=outside ? bounds : undefined;
    if (!outside) state.viewportReader?.reset();
    scheduleLivePaint();
  },120);
}
densityMap.onViewBoundsChange=contrastMap.onViewBoundsChange=updateHeatmapViewport;
function sceneViewKey(input) {
  return JSON.stringify([input.scene, input.wallSide, input.wallLengthM, input.driveToWallEnd, input.driveFromEntrance, input.drivePastEnds, input.fleetMotionRevision, input.routeRevision, input.freeRouteRevision, input.route, input.speedProfile, input.trajectory, input.vehicles, input.seed, input.sigmaM, input.deltaM, input.sigmaDGeometry, input.deltaD]);
}
let previewKey='',preview=[],previewBounds,previewFleetBounds,previewDomain,previewDrivePastEnds;
function previewWalls() {
  // Static truth preview uses exactly the accepted geometry used by the worker.
  try {
    const input = state.pendingInput ?? sceneFormInput(), key = sceneViewKey(input);
    if (key !== previewKey) {
      const geometry=createSceneGeometry(input);
      preview=geometry.walls;previewDomain=geometry.domain;previewBounds=geometry.cameraBounds;
      previewDrivePastEnds=input.drivePastEnds;
      previewFleetBounds=geometry.fleetCameraBounds?.[input.vehicles-1];previewKey=key;
    }
    return preview;
  } catch (error) {
    notice(`Wall preview unavailable: ${error.message}${preview.length ? ' Showing the previous wall.' : ''}`);
    return preview;
  }
}
function renderSelected({layoutOnly=false,framesOnly=false}={}) {
  // Keep every result, but defer hidden-tab chart work until visibility returns.
  if (document.hidden) return;
  const frame = state.frames[state.selected - 1], evaluation = state.evaluations[state.selected - 1], scenario = state.scenario;
  const legacy=!!state.protocol && !state.protocol.echoSpline;
  const first=legacy?'guarded':'echoSpline', second=legacy?'baseline':'guarded';
  const predict=isDirectPredictRecord(state.protocol?.guarded);
  const bank=predict || state.protocol?.guarded?.revision==='direct-bank-c-20261209';
  const localName=predict?'Direct Predict':'Direct Bank C';
  // The form is disabled while the worker prepares the same selected scene.
  const runInput=scenario?.input??state.pendingInput;
  const mode=runInput?runInput.apMode:form.elements.apMode?.disabled?null:form.elements.apMode?.value;
  const lane=(key,field,fallback)=>{
    const [menuId,choice='geometry']=(form.elements.namedItem(field)?.value??fallback).split(':');
    const saved=state.protocol?.[key],id=legacy?(key===first?'wmp':'wmf'):saved?.id??(saved?fallback:menuId);
    const variant=rightMethods[id]?.slamVariant??saved?.slamVariant??choice;
    const apMode=saved?saved.parameters?.apMode:mode && mode!=='off' && usesAP(id,mode,variant)?mode:null;
    const fixedAPs=saved?.parameters?.fixedAPs ?? (apMode && apMode!=='off'?apLayouts[apMode]:undefined);
    const name=recordedMethodName(saved)??(isSplineSlam(id)
      ? slamVariantName(id,variant,apMode?apLabel(apMode):'')
      : rightMethods[id]?.name??'EchoSpline');
    const inferred=isSplineSlam(id) && (!saved || ['starts-and-echoes','starts-echoes-ap','anchor-echoes-and-direct-ranges','drive-sensors-echoes-and-direct-ranges'].includes(saved.parameters?.poseInputs));
    return {id,variant,saved,apMode,fixedAPs,name,inferred,curve:id==='echoSpline'||!!rightMethods[id]?.curves};
  };
  const left=lane(first,'leftMethod','echoSpline'),right=lane(second,'rightMethod','wmp');
  const lanes={[first]:left,[second]:right};
  const names=legacy?['WM-P','WM-F']:left.name===right.name?['Left · '+left.name,'Right · '+right.name]:[left.name,right.name];
  const buttons=[$('methodGuarded'),$('methodBaseline')];
  [first,second].forEach((key,k)=>{buttons[k].dataset.method=key;setMethodLabel(buttons[k],names[k]);buttons[k].title=names[k];});
  if(!['compare',first,second].includes(state.method))state.method='compare';
  const selected=state.method==='compare'?first:state.method;
  const rightSolo=state.method===second && right.curve;
  const leftSolo=state.method===first && left.curve;
  const oneCurve=leftSolo || rightSolo;
  const curveView=oneCurve || left.curve && right.curve && state.method==='compare';
  setMethodLabel($('interpolationLabel'),(legacy?'Map':curveView?lanes[selected].name:'WM-P')+' interpolation');
  $('showInterpolation').disabled=curveView;
  const layers = Object.fromEntries(['showEllipses', 'showVehicles', 'showSlamTruth', 'showProxy', 'showTruth', 'showSpecular', 'showDiffuse'].map(id => [id, $(id).checked]));
  const interpolate = $('showInterpolation').checked, kind = $('interpolationKind').value;
  $('centreLegend').hidden=curveView || !interpolate || !['centre','checked'].includes(kind) || !layers.showProxy;
  $('interpolationKind').disabled = curveView || !interpolate && state.method === 'compare';
  const independently=!!state.methodFrames&&!legacy;
  const records={};
  state.nextMapPaintAt=undefined;
  for(const method of [first,second]){
    const list=state.methodFrames?.[method];
    if(list){
      records[method]=state.replay?list.findLast(s=>(s.displayAt??s.at)<=state.replayPosition):
        state.followLive && ['running','paused'].includes(state.mode)?liveMethodFrame(list):list[state.selected-1];
      const next=list[records[method]?.t??0]?.displayAt;
      if(state.followLive && state.mode==='running' && next!=null)
        state.nextMapPaintAt=Math.min(state.nextMapPaintAt??Infinity,next);
    }
  }
  const methodResult=method=>independently?records[method]?.result:frame?.methods?.[method];
  const ranging=$('rangingVehicles');
  if(ranging){
    const selections=(state.method==='compare'?[first,second]:[selected])
      .map(key=>methodResult(key)?.selectedVehicles).filter(Boolean);
    const groups=[...new Set(selections.map(ids=>ids.map(id=>'V'+id).join(' · ')))];
    ranging.hidden=!groups.length;
    ranging.textContent=groups.length?'Ranging (10 pairs) '+groups.join(' / '):'';
  }
  const methodEvaluation=method=>independently?records[method]?.evaluation:evaluation?.methods?.[method];
  const methodT=method=>independently?(records[method]?.t??0):(frame?.t??0);
  const visibleBridges = method => {
    const map = methodResult(method);
    if(kind==='checked' && map?.checkedChains?.length) {
      return [...map.bridges,...map.extendedBridges,...map.checkedChains.map(l=>({from:l.from,to:l.to,checkedCentrePoints:l.points}))];
    }
    return (kind === 'extended' || kind === 'checked') && map?.extendedBridges?.length ? [...map.bridges, ...map.extendedBridges] : map?.bridges ?? [];
  };
  const walls = scenario?.walls ?? previewWalls();
  let fieldFrame=frame;
  if (independently) {
    // A late field may only hold its own panes. Never hold the wall estimate or show a field ahead of it.
    fieldFrame=undefined;
    for (let t=methodT(first);t>0 && !fieldFrame;t--) {
      const sample=state.methodFrames.echoSpline[t-1];
      fieldFrame=sample.field ?? state.frames[t-1];
    }
  }
  if (fieldFrame && state.panBounds) {
    state.viewportReader??=createViewportReadout(()=>makeWorker('field',undefined,{track:false}),scheduleLivePaint,
      error=>notice(`Heatmap update failed: ${error.message}`));
    fieldFrame=state.viewportReader.read({baseGrid:state.grid, numerical:{band:scenario.input.band,perimeter:scenario.input.perimeter},
      wire:scenario.wire,bounds:state.panBounds,t:fieldFrame.t}) ?? fieldFrame;
  }
  const displayedFrame = method => independently ? records[method] : frame;
  // Keep the cell reading when layout alone redraws the same frames.
  if (!layoutOnly || fieldFrame!==densityMap.state?.frame ||
      displayedFrame(selected)!==map.state?.frame || displayedFrame(second)!==baselineMap.state?.frame) {
    hoverGeneration++;
    $('inspector').textContent = '';
  }
  const fieldT = fieldFrame?.t ?? 0;
  const fleetBounds=scenario ? scenario.fleetCameraBounds?.[scenario.input.vehicles-1] : previewFleetBounds;
  const display={ sceneKey:scenario?.input ? sceneViewKey(scenario.input) : previewKey, interpolation: interpolate ? kind : 'off', grid: state.grid, domain: scenario?.domain ?? previewDomain ?? PAPER_DOMAIN, frame:fieldFrame, truth: scenario?.truth[fieldT - 1], wire: scenario?.wire[fieldT - 1], walls,wallRange:wallXRange(scenario),cameraBounds:fleetBounds ?? scenario?.cameraBounds ?? previewBounds,
    bridges: visibleBridges(selected),
    candidates: frame?.methods?.[selected]?.candidates ?? frame?.candidates ?? [], observed: evaluation?.observed, layers, heatField: $('heatField').value, scaleMode: $('scaleMode').value,
    history: scenario?.wire.slice(0, fieldT),aspectMode:$('aspectMode').value };
  // Leave space around the start and end markers without extending the wall.
  if(scenario ? scenario.input.drivePastEnds : previewDrivePastEnds)display.xRange=[-18,display.domain[1]+18];
  $('mapPair').dataset.mode=state.method;
  $('baselinePane').hidden=state.method!=='compare';
  const longName=k=>lanes[k].id==='wmp'?'WM-P (Wall Mapping with Pair Tracking)':
    lanes[k].id==='wmf'?'WM-F (Wall Mapping with Fixed Segments)':lanes[k].name;
  $('primaryMapName').textContent=longName(selected);
  $('primaryMapName').parentElement.classList?.toggle('baseline-name',selected===second);
  $('secondaryMapName').textContent=longName(second);
  const slamSides=[first,second].filter(k=>isSplineSlam(lanes[k].id) && (state.method==='compare' || state.method===k));
  const showSlam=slamSides.length>0;
  // Share a fixed survey extent across the visible maps, including the preview.
  const sites=slamSides.flatMap(k=>lanes[k].fixedAPs??[]);
  $('slamAPLegend').hidden=!sites.length;
  // Reserve the 75 m context only on the upper maps. The fields fit the wall and fleet.
  const mapView={...display,preferredYSpan:fleetBounds ? 75 : undefined,xRange:display.xRange??[-10,display.domain[1]+10]};
  if(sites.length){
    const bounds=[...mapView.xRange,...(display.cameraBounds??display.domain).slice(2)];
    for(const site of sites)for(let i=0;i<2;i++){
      bounds[2*i]=Math.min(bounds[2*i],site[i]-6);
      bounds[2*i+1]=Math.max(bounds[2*i+1],site[i]+6);
    }
    mapView.cameraBounds=bounds;
    mapView.xRange=bounds.slice(0,2);
    mapView.sceneKey+='|ap'+JSON.stringify(sites);
  }
  let poseBounds=null;
  for(const key of slamSides){
    const overlay=slamMapFrame(scenario,methodT(key),methodResult(key),state.methodFrames?.[key],state.frames,key);
    lanes[key].overlay=overlay;
    if(!overlay)continue;
    const bounds=slamMapBounds(mapView.cameraBounds,mapView.domain,overlay,layers.showVehicles,layers.showSlamTruth,layers.showProxy,mapView.xRange);
    poseBounds=poseBounds?bounds.map((value,i)=>i%2?Math.max(value,poseBounds[i]):Math.min(value,poseBounds[i])):bounds;
  }
  $('slamMetrics').hidden=$('poseHistory').hidden=!showSlam;
  $('poseLeftKey').hidden=!slamSides.includes(first);
  $('poseRightKey').hidden=!slamSides.includes(second);
  $('slamPoseSideField').hidden=slamSides.length!==2;
  $('trajectoryLegend').hidden=showSlam && (state.method!=='compare' || slamSides.length===2);
  for(const id of ['slamPoseLegend','slamTrueLegend','slamTruthToggle','slamVehicleDetails'])$(id).hidden=!showSlam;
  $('slamSensorNote').hidden=!showSlam;
  if(showSlam){
    const key=slamSides.length===2?$('slamPoseSide').value:slamSides[0];
    const {saved,id,variant,apMode,overlay:poseOverlay,inferred:inferredEllipseFoci}=lanes[key];
    const anchors=lanes[key].fixedAPs;
    const observations=id!=='spline-slam'?'V1’s start, inter-vehicle distances, echoes':'Echoes';
    $('slamSensorNote').textContent=anchors?.length
      ? observations+' and ranges to fixed '+(anchors.length===1?'AP':'APs')+' at '+anchors.map(([x,y])=>`(${x}, ${y})`.replaceAll('-','−')).join(', ')+' m.'
      : variant==='drive' || variant==='drive-survey'
      ? observations+', signed speed and yaw rate. Each vehicle reports heading once when it first moves. No APs. '+
        (variant==='drive-survey'?'V1 starts at its exact position. Other starting positions have a 0.3 m standard deviation per axis.':'Only V1’s start is known. The initial fleet orientation may be ambiguous.')
      : bank
      ? localName+' uses only V1’s initial position and heading, direct distances and reflected ranges. The map uses estimated positions. Run computes a final wall. Step computes a wall through the selected snapshot.'
      : inferredEllipseFoci
      ? (id==='spline-slam'?'Positions after the start are estimated from reflected ranges.':saved?.parameters?.knownInitialHeading?'V1’s initial position and heading are known. Range changes constrain startup motion. The wall is estimated from Direct Ranges.':'Ranges and V1’s start leave the map’s absolute rotation and reflection ambiguous.')+' Map ellipses use estimated positions.'
      : 'Recorded run with displacement measurements. The current method estimates motion from ranges.';
    if(anchors?.length===2){
      const t=methodT(key),ranges=scenario?.wire[t-1]?.slamAP?.ranges;
      if(t===1 && id==='spline-slam' && ranges){
        $('slamSensorNote').append(' Snapshot 1 · No AP readings during the initial survey.');
      }else if(ranges && (ranges[0]?.length===4 || apPlans[apMode]?.limited)){
        const totals=Array(scenario.input.vehicles).fill(0);
        for(const [i,,,samples] of ranges)totals[i]+=samples;
        const plan=apPlans[apMode],budget=plan?.limited?'/'+2*plan.m:'';
        const vehicles=totals.map((n,i)=>`V${i+1}\u00a0(${n}${budget})`).join(', ');
        const timing=plan?.limited?'AP readings received':
          plan?.timed && t>1?'Timed readings from both APs (t − 0.40 to t − 0.10)':'Independent readings from both APs';
        $('slamSensorNote').append(` Snapshot ${t} · ${timing} · ${vehicles}.`);
      }
    }
    const error=methodEvaluation(key)?.poseRmseM;
    const allStarts=poseOverlay?.knownStarts;
    const count=poseOverlay?.reference.length??0;
    const peers=poseOverlay?.allVehicles?'V1–V'+count:(count===2?'V2':'V2–V'+count);
    const fleetStarts=allStarts?.length || (!poseOverlay && (state.protocol?saved?.parameters?.knownStartVehicles==='all':id==='spline-slam'));
    $('slamStartColumn').hidden=!fleetStarts;
    const score=Number.isFinite(error)?`RMSE (${peers}) ${error.toFixed(2)} m`:'Awaiting position estimates';
    const trajectory=inferredEllipseFoci && Number.isFinite(poseOverlay?.trajectoryRmseM)
      ? ' · Trajectory RMSE '+poseOverlay.trajectoryRmseM.toFixed(2)+' m' : '';
    const prefix=slamSides.length!==2?'':key===first?'Left · ':'Right · ';
    $('slamPoseLabel').textContent=poseOverlay?`${prefix}Snapshot ${poseOverlay.t} · ${score}`+trajectory:'';
    if($('slamVehicleDetails').open){
      const format=p=>p?`(${p[0].toFixed(2)}, ${p[1].toFixed(2)})`:'—';
      const heading=saved?.parameters?.knownInitialHeading ? scenario?.wire?.[0]?.slamAnchorHeadingRad : undefined;
      $('slamTableCaption').textContent='World coordinates in metres'+
        (Number.isFinite(heading)?' · Initial heading '+(heading*180/Math.PI).toFixed(1)+'° from +x':'');
      const rows=(poseOverlay?.reference??[]).map((p,i)=>{
        const estimate=poseOverlay.estimated[i],row=document.createElement('tr');
        for(const [k,text] of ['V'+(i+1),format(estimate),format(p),estimate?Math.hypot(estimate[0]-p[0],estimate[1]-p[1]).toFixed(2):'—',...(allStarts?[format(allStarts[i])]:[])].entries()){
          const cell=document.createElement(k===0?'th':'td');if(k===0)cell.scope='row';
          cell.textContent=text;row.append(cell);
        }
        return row;
      });
      $('slamPoseRows').replaceChildren(...rows);
    }
  }
  $('previousCnnNote').hidden=left.id!=='spline-cnn' && right.id!=='spline-cnn';
  const primaryTitle=$('primaryMapName'),secondaryTitle=$('secondaryMapName');
  const rightPrimary=state.method===second;
  for(const [lane,selector,title] of [[left,$('leftMethod'),primaryTitle],[right,$('rightMethod'),rightPrimary?primaryTitle:secondaryTitle]]){
    const isLeft=lane===left;
    if(selector.parentElement!==title.parentElement)title.parentElement.append(selector);
    selector.hidden=legacy || (isLeft?rightPrimary:bank) || (lane.id!=='echoSpline' && !activeRightMethods.includes(lane.id));
    selector.title=lane.name;
    title.hidden=!selector.hidden;
  }
  const apDescription=k=>lanes[k].fixedAPs?.map(([x,y],i)=>', AP'+(i+1)+' at ('+x+', '+y+') m').join('')??'';
  $('baselineCanvas').setAttribute('aria-label',names[1]+' wall estimate, sharing the '+names[0]+' camera'+apDescription(second));
  $('mapCanvas').setAttribute('aria-label',longName(selected)+' wall estimate'+apDescription(selected));

  document.querySelectorAll('#methodMetrics [data-method-col]').forEach((th,i)=>{
    const item=i?right:left;
    const short=item.id==='gat-range-fit'?'GAT+GPR Fit':isSplineSlam(item.id)?
      (item.id==='drive-slam'?'Drive SLAM':item.id==='drive-slam-survey'?'Drive + survey':
       item.variant==='motion'?'SLAM · Motion':item.apMode?'SLAM · 2 APs':'SLAM · Geometry'):
      names[i].replace(/\s*\([^)]*\)/g,'').replace(/^EchoSpline-/,'');
    setMethodLabel(th,left.name===right.name?(i?'Right':'Left'):short);
    th.title=names[i];th.setAttribute('aria-label',names[i]);th.dataset.methodCol=i?'second':'first';
  });
  $('methodMetrics').classList.toggle('echo-only',state.method==='echoSpline');
  $('methodMetrics').classList.toggle('right-only',rightSolo);
  $('historySecond').parentElement.hidden=oneCurve;
  for(const opt of $('historyMetric').options)opt.disabled=curveView&&!['mapF1','recall','surfacePrecision'].includes(opt.value);
  if($('historyMetric').selectedOptions[0]?.disabled)$('historyMetric').value='mapF1';
  renderComputeTimes(first,second,selected,independently);
  for(const [view,method,labelId] of [[map,selected,'primaryProgress'],[baselineMap,second,'secondaryProgress']]){
    const paneFrame=displayedFrame(method);
    // A heatmap or the other estimator can finish between two updates of this pane.
    if (framesOnly && view.state?.grid===display.grid && view.state?.frame===paneFrame && view.state?.mode==='geometry'
      && (!poseBounds || poseBounds.every((v,i)=>v===view.state.slamBounds?.[i]))) continue;
    const t=methodT(method),sample=records[method],result=methodResult(method),label=$(labelId);
    label.textContent=result?.backend??(result?'CPU':'');
    label.hidden=!independently || !label.textContent;
    if(independently){
      const ms=sample?.totalMs??0;
      label.title=`Snapshot ${t}/${scenario?.input.snapshots ?? 0}. Cumulative estimator time at this point: ${(ms/1000).toFixed(3)} s.`;
      if(Number.isFinite(result?.ms)){
        label.title+=` This update: ${result.ms.toFixed(3)} ms.`;
        if(result.sharedSplineOwner==='echoSpline')label.title+=' Shared spline fitting is timed under EchoSpline.';
        if(bank && method===second){
          label.title+=' '+localName+' includes the local service round trip, charged once per batch.';
        }else if(result.backend){
          const gpuStages = [['splineGpu','spline candidate search'],['neuralGpu','neural inference'],['densityGpu','density field']]
            .filter(([key]) => result.device?.[key]).map(([,name]) => name);
          label.title+=` Estimator: ${result.backend}. GPU operations: ${result.gpuCallsThisStep??0} this update, ${result.gpuCalls??0} total.`;
          if(gpuStages.length) label.title+=` Enabled GPU stages: ${gpuStages.join(', ')}. Other processing: CPU.`;
          if(result.device?.fallbackReason) label.title+=` Device fallback: ${result.device.fallbackReason}.`;
          if(result.gpuMode==='resident'){
            label.title+=' Group normalization and SiLU: GPU.';
            if(result.gpuCompact)label.title+=` Wall-candidate readbacks: ${result.gpuReadbacks-result.gpuOverflowReadbacks}. Full-map fallbacks: ${result.gpuOverflowReadbacks}. Input/output bytes: ${result.gpuInputBytes}/${result.gpuOutputBytes}.`;
            else label.title+=` Wall-logit readbacks: ${result.gpuReadbacks}.`;
          }
          if(result.gpuAdapter)label.title+=` Adapter: ${result.gpuAdapter}.`;
        }
      }
      if(result?.selectedPairCount!=null){
        const interval=lanes[method].saved?.parameters?.selectionInterval;
        label.title+=` Selected pairs: ${result.selectedPairCount}/${result.availablePairCount}.`;
        if(result.selectedVehicles)label.title+=' Ranging vehicles: '+result.selectedVehicles.map(i=>'V'+i).join(', ')+'. Selected before ranging.';
        else if(interval)label.title+=` Pair selection updates every ${interval} snapshots.`;
      }
      const stages=result?.stageTotalsMs;
      if(stages)label.title+=` GAT inference: ${(stages.gat/1000).toFixed(3)} s. GPR fit and prediction: ${(stages.gpr/1000).toFixed(3)} s. Other processing: ${(Math.max(0,ms-stages.gat-stages.gpr)/1000).toFixed(3)} s.`;
    }
    view.set({...mapView,fixedAPs:lanes[method].fixedAPs,frame:paneFrame,truth:scenario?.truth[t-1],wire:scenario?.wire[t-1],
      fillPanel:showSlam,comparePlotWidth:state.method==='compare' ? 488 : undefined,
      history:scenario?.wire.slice(0,t),observed:methodEvaluation(method)?.observed,bridges:visibleBridges(method),
      curves:result?.supportedCurves??result?.curves,interpolatedCurves:result?.interpolatedCurves,slamOverlay:lanes[method].overlay??null,inferredEllipseFoci:lanes[method].inferred,slamBounds:poseBounds,candidates:result?.candidates??[],mode:'geometry'},framesOnly);
  }
  const previousGrid=densityMap.state?.frame?.grid, fieldGrid=fieldFrame?.grid;
  const fieldMoved=previousGrid && fieldGrid && (previousGrid.nx!==fieldGrid.nx || previousGrid.ny!==fieldGrid.ny ||
    previousGrid.domain.some((bound,i)=>bound!==fieldGrid.domain[i]));
  if (!framesOnly || densityMap.state?.grid!==display.grid || densityMap.state?.frame?.t!==fieldFrame?.t ||
      fieldMoved || !densityMap.state?.heatField) {
    const fieldLayers={showTruth:layers.showTruth,showVehicles:layers.showVehicles};
    densityMap.set({...display,layers:fieldLayers,heatField:'Dbar'},framesOnly);
    contrastMap.set({...display,layers:fieldLayers,heatField:'betaHat'},framesOnly);
  }
  const snapshotTotal=scenario?.input.snapshots ?? form.elements.namedItem('snapshots').value;
  state.displayedFieldT=fieldT;
  $('snapshotLabel').textContent = `${fieldT} / ${snapshotTotal}`;
  if (independently && (state.replay || ['running','paused'].includes(state.mode))) {
    $('timeSlider').max = state.replay ? Math.max(1,state.frames.length) : snapshotTotal;
    $('timeSlider').value = fieldT;
  }
  const visibleEvaluation=independently?{methods:{[first]:methodEvaluation(first),[second]:methodEvaluation(second)}}:evaluation;
  renderInterpolationPanel($, state.method, kind, visibleEvaluation, fmt, legacy, names[1], rightSolo, names[0], leftSolo);
  if(state.method==='compare' && independently && methodT(first)!==methodT(second))
    $('evaluationNote').textContent='0.4 m tolerance · different snapshots';
  if(bank && showSlam && !methodResult(second)?.mapUpdated)
    $('evaluationNote').textContent=localName+' · wall at the end of the requested sequence';
  for (const [method,prefix] of [[first,''],[second,'b']]) {
    const e=methodEvaluation(method) ?? (!independently && method==='guarded' ? evaluation : null);
    const node=(name)=>$(prefix ? prefix+name[0].toUpperCase()+name.slice(1) : name);
    const lane=lanes[method],overlay=lane.overlay;
    const position=overlay && methodEvaluation(method)?.poseRmseM,trajectory=lane.inferred && overlay?.trajectoryRmseM;
    node('poseSnapshot').textContent=overlay?.t ?? '—';
    node('poseRmseValue').textContent=Number.isFinite(position)?position.toFixed(2):'—';
    node('trajectoryRmseValue').textContent=Number.isFinite(trajectory)?trajectory.toFixed(2):'—';
    node('recallValue').textContent=e?.recall==null ? '—' : fmt(100*e.recall,1);
    const shownMap=interpolationResult(e,interpolate ? kind : 'off'), mapScore=shownMap?.mapF1;
    for(const key of ['mapPrecision','wholeWallRecall']){
      const value=shownMap?.[key];
      node(key+'Value').textContent=value==null?'—':fmt(100*value,1);
    }
    node('mapOffWallMValue').textContent=fmt(shownMap?.mapOffWallM,2);
    node('mapF1Value').textContent=mapScore==null ? '—' : fmt(100*mapScore,1);
  }
  for (const button of document.querySelectorAll('[data-method]')) button.setAttribute('aria-pressed',String(button.dataset.method===state.method));
  const historyMetric = $(state.method === 'compare' || oneCurve ? 'historyMetric' : 'interpolationChartMetric').value;
  const history=independently?Array.from({length:Math.max(methodT(first),methodT(second))},(_,i)=>({
    t:i+1,methods:{[first]:i<methodT(first)?state.methodFrames[first][i].evaluation:null,
      [second]:i<methodT(second)?state.methodFrames[second][i].evaluation:null}
  })):state.evaluations.slice(0,state.selected);
  if(showSlam){
    const chart=$('poseChart');
    const peak=drawComparisonHistory(chart,history,'poseRmseM',Number(snapshotTotal),state.method,kind,legacy,rightSolo,leftSolo,$('poseScale').value);
    const scaleNote=peak ? ` Early peak ${peak.y.toFixed(2)} m at snapshot ${peak.x} exceeds the scale. Select Full to see all values.` : '';
    chart.setAttribute('aria-label','Position RMSE in metres by snapshot for '+slamSides.map(k=>k===first?names[0]:names[1]).join(' and ')+'.'+scaleNote+' Use the snapshot slider to read values.');
  }
  drawComparisonHistory($('metricChart'),history,historyMetric,Number(snapshotTotal),state.method,state.method==='compare' && !interpolate ? 'off' : kind,legacy,rightSolo,leftSolo);
  renderDiagnostics();
}
function liveMethodFrame(list) {
  const last=list.at(-1);
  if (last?.displayAt==null || state.mode!=='running') return last;
  const elapsed=Math.max(last.at,computeElapsedMs(null,false)??0);
  return list.findLast(s=>(s.displayAt??s.at)<=elapsed);
}
function computeElapsedMs(method,independently,now=performance.now()){
  const list=independently ? state.methodFrames?.[method] : null;
  const total=state.scenario?.input.snapshots??state.pendingInput?.snapshots;
  if(list?.length>=total && Number.isFinite(list.at(-1)?.at))return list.at(-1).at;
  const clock=state.computeClock;
  // Older saved runs have completion timestamps but no live-clock messages.
  if(!clock)return list?.at(-1)?.at??(state.frames.length ? null : 0);
  return clock.elapsedMs+(clock.startedAt===null?0:Math.max(0,now-clock.startedAt));
}
function syncComputeClock(elapsedMs,running){
  // A queued completion from another worker can be older than time already shown on screen.
  if (running && state.computeClock?.startedAt!=null) elapsedMs=Math.max(elapsedMs,computeElapsedMs(null,false));
  state.computeClock={elapsedMs,startedAt:running?performance.now():null};
  if(!state.computePaint)paintComputeClock();
}
function paintComputeClock(){
  state.computePaint=0;
  if(document.hidden)return;
  if(state.computeDisplay)renderComputeTimes(...state.computeDisplay);
  if(state.nextMapPaintAt!=null && computeElapsedMs(null,false)>=state.nextMapPaintAt){
    state.nextMapPaintAt=undefined;
    updateComparisonStatus();
    scheduleLivePaint();
  }
  if(state.computeClock?.startedAt!=null)state.computePaint=requestAnimationFrame(paintComputeClock);
}
function renderComputeTimes(first,second,selected,independently){
  state.computeDisplay=[first,second,selected,independently];
  const now=performance.now();
  const computeTimes={};
  for(const method of [first,second]){
    const times=independently ? state.methodFrames[method].map(frame=>frame.result?.ms)
      : state.frames.map(frame=>frame.methods?.[method]?.ms);
    const ms=computeElapsedMs(method,independently,now);
    const valid=times.every(time=>Number.isFinite(time) && time>=0);
    computeTimes[method]={
      total:Number.isFinite(ms) && ms>=0 ? (ms/1000).toFixed(3) : '—',
      p95:valid && times.length ? percentile(times,.95).toFixed(1) : '—'
    };
  }
  $('computeTimeValue').textContent=computeTimes[first].total;
  $('bComputeTimeValue').textContent=computeTimes[second].total;
  $('updateP95Value').textContent=computeTimes[first].p95;
  $('bUpdateP95Value').textContent=computeTimes[second].p95;
  $('interpolationComputeTimeValue').textContent=computeTimes[selected].total;
  $('interpolationUpdateP95Value').textContent=computeTimes[selected].p95;
  $('primaryTimer').textContent=`${computeTimes[selected].total} s`;
  $('secondaryTimer').textContent=`${computeTimes[second].total} s`;
}

// Sweep diagnostics are post-hoc only; this separate worker never feeds an estimator.
function sweepDiagnosticWorker() {
  return diagnosticWorker ??= makeWorker('eval');
}
const diagnosticView = createDiagnosticView({
  elements: Object.fromEntries(['diagnosticSourceSelect', 'configSelect', 'diagnosticSummary', 'diagnosticScope',
    'diagnosticProfileStatus', 'diagnosticChart', 'profileChart', 'countChart'].map(id => [id, $(id)])),
  drawHistogram, drawCounts, drawProfile, setMathText,
  loadSweepSource: run => sweepDiagnosticWorker().request({ type: 'sweep-source', input: run.input }),
  loadSweepProfile: async (run, configIndex) => (await sweepDiagnosticWorker().request({ type: 'sweep-profile', input: run.input, configIndex })).profile,
  loadComparisonProfile: async (comparison, configIndex) => {
    if (!evalWorker) throw new Error('Comparison profile is unavailable.');
    return (await evalWorker.request({ type: 'profile', t: comparison.t, configIndex })).profile;
  },
});
function renderDiagnostics() {
  const frame = state.frames[state.selected - 1], diagnostics = state.evaluations[state.selected - 1]?.diagnostics;
  diagnosticView.render({ comparison: frame && diagnostics && state.scenario ? {
    key: String(state.generation), t: frame.t, input: state.scenario.input, domain: state.scenario.domain,
    configs: state.scenario.truth[state.selected - 1].configs, diagnostics,
  } : null, sweepRuns: state.sweepRuns, visible: $('analysisDialog').open && !$('diagnosticPanel').hidden });
}
function replayTick(time) {
  if (!state.replay) return;
  if (['running', 'paused'].includes(state.mode)) { stopReplay(); return; }
  const times = state.frameTimes, previous = state.selected,previousTime=state.replayPosition;
  const elapsed = Math.max(0, time - state.replayAt);
  if (previous === times.length) {
    if (elapsed >= 1000) {
      state.selected = state.methodFrames?0:1;
      state.replayPosition = 0;
      state.replayAt = time;
    }
  } else {
    state.replayAt += elapsed;
    state.replayPosition += elapsed * Number($('playbackSpeed').value);
    state.selected = times.findLastIndex(at => at <= state.replayPosition) + 1;
  }
  const methodChanged=state.methodFrames && Object.values(state.methodFrames).some(list=>
    list.findLastIndex(s=>(s.displayAt??s.at)<=previousTime)!==list.findLastIndex(s=>(s.displayAt??s.at)<=state.replayPosition));
  if (state.selected !== previous || methodChanged) {
    $('timeSlider').value = state.selected; renderSelected({framesOnly:true});
    // Start the unscaled hold after drawing the final metrics, even on a late repaint.
    if (state.selected === times.length) state.replayAt = performance.now();
  }
  replayFrame = requestAnimationFrame(replayTick);
}
function toggleReplay() {
  if (['running', 'paused'].includes(state.mode) || !state.frames.length) return;
  if (state.replay) stopReplay(); else {
    if (state.selected === state.frames.length) state.selected = 1;
    state.followLive = false; state.replay = true; state.replayAt = performance.now();
    if(state.methodFrames && state.selected===1)state.selected=0;
    state.replayPosition = state.frameTimes[state.selected - 1]??0;
    $('timeSlider').value = state.selected; renderSelected();
    for (const id of ['replayButton', 'completedReplayButton']) if ($(id)) $(id).textContent = 'Stop';
    replayFrame = requestAnimationFrame(replayTick);
  }
}
function replayFromStart() {
  if (state.mode !== 'done' || !state.valid || !state.frames.length || state.connecting) return;
  if (state.replay) { stopReplay(); return; }
  state.selected = 1; toggleReplay();
}
function resetView() {
  for (const view of [map,baselineMap,densityMap,contrastMap]) view.fit();
}
$('runButton').onclick = () => prepare();
$('newMapRun').onclick = () => prepare({newMap:true});
$('pauseButton').onclick = () => commandRun(state.mode === 'paused' ? 'resume' : 'pause');
$('stepButton').onclick = () => { state.mode === 'paused' ? commandRun('step') : prepare({single:true}); };
$('firstSnapshot').onclick = resetView;
$('cancelButton').onclick = () => { cancel(); notice('Cancelled. Completed snapshots remain available.'); };
$('wallConfiguration').onchange = event => {
  const selected=event.target.value;
  form.elements.scene.value='layered';
  form.elements.wallSide.value=selected.startsWith('upper')?'upper':selected;
  useSelectedRoute();
  updateSpeedControl();
  $('wallGapNote').hidden = selected !== 'both';
};
form.elements.seed.addEventListener('change',useSelectedRoute);
for(const field of [form.elements.vehicles,form.elements.snapshots,form.elements.apMode])
  for(const event of ['input','change'])field.addEventListener(event,updateSlamControl);
$('rightMethod').addEventListener('change', changeMethod);
$('leftMethod').addEventListener('change', changeMethod);
function changeMethod() {
  const rerun=state.frames.length>0;
  updateSlamControl();
  form.dispatchEvent(new Event('change'));
  if(rerun)void prepare();
}
$('computeDevice').addEventListener('change', () => form.dispatchEvent(new Event('change')));
form.addEventListener('change', () => { state.sweepRuns = []; notice('Parameters changed. Run again to compare methods.'); cancel(true); renderSweep(); $('sweepStatus').textContent = 'No results yet.'; try { const input = settings(); renderThresholdProtocol(echoProtocol(input)); location.hash = `v1=${encodeURIComponent(JSON.stringify(input))}`; } catch (e) { notice(e.message); } });
form.addEventListener('change', () => warmSelectedInput());
$('timeSlider').oninput = () => {
  if (['running', 'paused'].includes(state.mode)) {
    $('timeSlider').value = state.methodFrames ? state.displayedFieldT ?? 0 : state.selected;
    return;
  }
  stopReplay(); state.followLive = false; state.selected = Number($('timeSlider').value); hoverGeneration++; renderSelected();
};
$('replayButton').onclick = toggleReplay;
if ($('completedReplayButton')) $('completedReplayButton').onclick = replayFromStart;
document.addEventListener('visibilitychange', () => {
  if (!document.hidden) {
    if (state.replay) state.replayAt = performance.now();
    controls(); renderSelected(); renderSweep();
    if(!state.computePaint)paintComputeClock();
    if (state.notice) notice(state.notice);
  }
});
document.addEventListener('keydown', event => {
  if ($('aboutDialog').open || $('shareDialog').open || $('analysisDialog').open) return;
  if (event.key === 'Enter' && (event.metaKey || event.ctrlKey) && !event.altKey) {
    if (event.isComposing || event.defaultPrevented) return;
    event.preventDefault();
    if (!event.repeat) $(event.shiftKey ? 'newMapRun' : 'runButton').click();
    return;
  }
  if (event.target.matches('input,select,textarea,button,#inspector')) return;
  if (['running', 'paused'].includes(state.mode)) return;
  if (event.code === 'Space') { event.preventDefault(); toggleReplay(); }
  if (['ArrowLeft', 'ArrowRight'].includes(event.key) && state.frames.length) {
    event.preventDefault(); stopReplay(); state.followLive = false; state.selected = Math.max(1, Math.min(state.frames.length, state.selected + (event.key === 'ArrowRight' ? 1 : -1)));
    $('timeSlider').value = state.selected; renderSelected();
  }
});
$('slamPoseSide').onchange=()=>renderSelected();
$('slamVehicleDetails').ontoggle=()=>{if($('slamVehicleDetails').open)renderSelected();};
for (const id of ['showInterpolation', 'interpolationKind', 'showEllipses', 'showVehicles', 'showSlamTruth', 'showProxy', 'showTruth', 'showSpecular', 'showDiffuse', 'heatField', 'scaleMode','poseScale','historyMetric','interpolationChartMetric','aspectMode']) $(id).onchange = renderSelected;
$('fitView').onclick = () => { for (const view of [map,baselineMap,densityMap,contrastMap]) view.fit(true); }; $('zoomIn').onclick = () => map.zoom(1.3); $('zoomOut').onclick = () => map.zoom(1 / 1.3);
for (const [prefix,view] of [['density',densityMap],['contrast',contrastMap]]) {
  $(prefix+'ZoomIn').onclick = () => view.zoom(1.3);
  $(prefix+'ZoomOut').onclick = () => view.zoom(1 / 1.3);
  $(prefix+'ResetView').onclick = () => view.fit();
}
$('aboutButton').onclick = () => $('aboutDialog').showModal(); $('closeAbout').onclick = () => $('aboutDialog').close();
$('themeButton').onclick = () => {
  const dark = document.documentElement.dataset.theme === 'dark' || (!document.documentElement.dataset.theme && matchMedia('(prefers-color-scheme: dark)').matches);
  document.documentElement.dataset.theme = dark ? 'light' : 'dark'; $('themeButton').setAttribute('aria-label',dark ? 'Switch to dark theme' : 'Switch to light theme'); renderSelected(); renderSweep();
};
for (const button of document.querySelectorAll('[data-tab]')) button.onclick = () => {
  for (const tab of document.querySelectorAll('[data-tab]')) {
    const selected = tab === button; tab.setAttribute('aria-selected', selected); tab.tabIndex=selected ? 0 : -1; $(tab.dataset.tab).hidden = !selected;
  }
  renderSelected(); renderSweep();
};
// Device measurements use the original independent estimator workers, with one active worker.
for (const id of activeRightMethods) $('deviceBenchmarkMethods').add(new Option(isSplineSlam(id)?slamVariantName(id):rightMethods[id].name, id));
function renderDeviceBenchmark(record) {
  const body = $('deviceBenchmarkTable').querySelector('tbody'); body.replaceChildren();
  for (const row of benchmarkDisplayRows(record)) {
    const tr = document.createElement('tr');
    const values = [row.caseId, row.method === 'echoSpline' ? 'EchoSpline' : isSplineSlam(row.method)?slamVariantName(row.method,row.slamVariant,row.apMode?apLabel(row.apMode):''):rightMethods[row.method].name,
      row.device, row.n, row.n ? `${fmt(row.medianMs, 1)} (${fmt(row.minMs, 1)}–${fmt(row.maxMs, 1)})`
        : row.diagnosticMs == null ? '—' : `${fmt(row.diagnosticMs, 1)} · ${row.timingStage} only`, fmt(row.finalMapF1 == null ? null : row.finalMapF1 * 100, 2),
      row.excludedReason ? row.excludedReason + (row.maxCandidatePatchDisplacementBoundM ? `; patch displacement bound ${fmt(row.maxCandidatePatchDisplacementBoundM, 3)} m` : '')
        + (row.discreteOutputChanges ? `; ${row.discreteOutputChanges} discrete changes` : '')
        : !row.backendVerified ? 'GPU unavailable' : row.admissible ? row.outputExact ? 'Identical output' : 'Within 2 mm; same F₁' : 'Rejected: output differs'];
    for (const value of values) { const td = document.createElement('td'); td.textContent = value; tr.append(td); }
    body.append(tr);
  }
  const summary = { schema: record.schema, status: record.status, completed: record.completed, total: record.total,
    cases:record.cases.map(({id,input})=>({id,trajectory:input.trajectory??'scene default'})),
    source: record.source && {revision:record.source.revision,dirtySourceHash:record.source.dirtySourceHash}, saved: record.saved ?? false, saveError: record.saveError, error: record.error, summary: record.summary,
    excluded: record.trials.filter(t => t.status !== 'complete' || t.rejection).map(t => ({ caseId:t.caseId, method:t.method,
      device:t.variant.id, stage:t.stage, round:t.round, status:t.status, error:t.error, reason:t.rejection ?? t.reason })) };
  $('deviceBenchmarkSummary').textContent = JSON.stringify(summary, null, 2);
}
$('deviceBenchmarkRun').onclick = async () => {
  if (state.deviceBenchmark || state.sweep || ['running', 'paused'].includes(state.mode)) return;
  let handle;
  try {
    const base = settings(), selected = $('deviceBenchmarkMethods').value;
    const methods = selected === 'all' ? benchmarkMethods : [selected === 'selected' ? base.rightMethod ?? 'wmp' : selected];
    const cases = benchmarkCases(base, $('deviceBenchmarkScope').value);
    stopReplay(); runPreloader.dispose();
    handle = startDeviceBenchmark({ cases, methods, repeats:Number($('deviceBenchmarkRepeats').value), warmup:$('deviceBenchmarkWarmup').value === '1',
      source:provenance, localSave:['127.0.0.1','localhost','[::1]'].includes(location.hostname) && new URLSearchParams(location.search).get('benchmarkSave') === '1',
      onProgress: event => {
        state.deviceBenchmarkResult = event.record;
        const status = $('deviceBenchmarkStatus'); status.textContent = event.message;
        status.dataset.state = event.phase; status.dataset.completed = String(event.record.completed);
        $('deviceBenchmarkProgress').max = event.record.total; $('deviceBenchmarkProgress').value = event.record.completed;
        if (!['running','preparing'].includes(event.phase)) renderDeviceBenchmark(event.record);
        $('deviceBenchmarkExport').disabled = false;
      } });
    state.deviceBenchmark = handle; controls();
    state.deviceBenchmarkResult = await handle.promise;
    renderDeviceBenchmark(state.deviceBenchmarkResult);
  } catch (error) {
    $('deviceBenchmarkStatus').textContent = error.message; $('deviceBenchmarkStatus').dataset.state = 'failed';
  } finally {
    if (state.deviceBenchmark === handle) state.deviceBenchmark = null;
    controls();
  }
};
$('deviceBenchmarkCancel').onclick = () => state.deviceBenchmark?.cancel();
$('deviceBenchmarkExport').onclick = () => {
  if (state.deviceBenchmarkResult) download(new Blob([JSON.stringify(state.deviceBenchmarkResult, jsonValue)], {type:'application/json'}), 'echomap-device-benchmark.json');
};

function renderSweep() {
  renderDiagnostics();
  if (document.hidden || $('sweepPanel').hidden) return;
  const aggregates = aggregateRuns(state.sweepRuns);
  for (const [method, canvas] of [[aggregates.some(row=>row.method==='baseline')?'guarded':'echoSpline','sweepChart'],[aggregates.some(row=>row.method==='baseline')?'baseline':'guarded','sweepBaselineChart']])
    { const protocol=aggregates.find(r=>r.method===method)?.protocol, title=recordedMethodName(protocol) ?? ({echoSpline:'EchoSpline',guarded:'WM-P',baseline:'WM-F'})[method];$(canvas).previousElementSibling.textContent=title;$(canvas).setAttribute('aria-label',title+' observed recall');drawSweep($(canvas), aggregates.filter(row => row.method === method), [], 'recall'); }
  const body = $('sweepTable').querySelector('tbody'); body.replaceChildren();
  const statistic = (metric, total, scale = 1, places = 3) => {
    const counts = `valid ${metric.n}/${total}, failed ${metric.failed}, missing ${metric.missing}`;
    return metric.failed ? `Includes failures (${counts})` : `${fmt(metric.mean == null ? null : scale * metric.mean, places)} ± ${fmt(metric.sd == null ? null : scale * metric.sd, places)} (${counts})`;
  };
  for (const row of aggregates) {
    const tr = document.createElement('tr');
    for (const value of [recordedMethodName(row.protocol) ?? ({echoSpline:"EchoSpline",guarded:"WM-P",baseline:"WM-F"})[row.method] ?? row.method, row.roughness, row.sigmaD, row.n, statistic(row.precision, row.n, 100, 1), statistic(row.recall, row.n, 100, 1), statistic(row.p95, row.n), statistic(row.offwall, row.n, 100, 1)]) {
      const cell = document.createElement('td');
      const terms = String(value).split(' ± ');
      if (terms.length === 2) setMathText(cell, [terms[0] + ' ', { tex: String.raw`\pm` }, ' ' + terms[1]]);
      else cell.textContent = value;
      tr.append(cell);
    }
    body.append(tr);
  }
}
async function runSweep(jobs, resumeId) {
  if (state.connecting) { $('sweepStatus').textContent = 'The compute server is not connected. Reload after restarting the server.'; return; }
  const generation = state.generation; let handle, statusTimer;
  const savedSweep = state.server?.savedSweep ?? state.server?.job;
  const loadingSaved = resumeId && savedSweep?.id === resumeId && ['done', 'cancelled'].includes(savedSweep.status);
  const activity = loadingSaved ? 'Loading saved sweep' : 'Running sweep';
  try {
    if (state.server && !resumeId) {
      state.connecting = true; controls();
      const job = await requestedServerJob('sweep',jobs);
      if (job) { resumeId = job.id; jobs = job.jobs; fillSettings(jobs[0]); }
      state.connecting = false;
    }
    state.sweepRuns = []; $('sweepButton').disabled = true; $('sweepCancel').disabled = false;
    const status = $('sweepStatus');
    let completedCount = 0;
    status.textContent = `${activity} · 0 / ${jobs.length} complete`;
    // Parallel experiments emit interleaved snapshot updates. Show only the
    // aggregate completed count, at most once per second; never pace computation.
    statusTimer = setInterval(() => {
      if (generation !== state.generation) { clearInterval(statusTimer); return; }
      const text = `${activity} · ${completedCount} / ${jobs.length} complete`;
      if (status.textContent !== text) status.textContent = text;
    }, 1000);
    const onProgress = ({ completed, total, results, progress }) => {
      if (generation !== state.generation) return;
      state.sweepRuns = results;
      if (progress?.type === 'command-error') {
        clearInterval(statusTimer);
        status.textContent = `${completed} / ${total} complete · Cancellation was not confirmed: ${progress.message}. The server job may still be running; retry Cancel sweep.`;
        return;
      }
      completedCount = completed;
      if (!progress || progress.type === 'sweep-result') renderSweep();
    };
    handle = state.sweep = state.server && (resumeId || jobs.every(serverSupportsMethod)) ? startServerSweep(state.server, jobs, onProgress, { resumeId }) : startSweep(jobs, onProgress);
    controls();
    const result = await handle.promise;
    if (generation !== state.generation) return;
    state.sweepRuns = result.results;
    status.textContent = `${result.cancelled ? 'Cancelled' : 'Complete'} · ${result.results.length} / ${jobs.length} experiments`;
    renderSweep();
  } catch (error) { if (generation === state.generation) $('sweepStatus').textContent = `Sweep stopped: ${error.message}`; }
  finally { clearInterval(statusTimer); state.connecting = false; if (state.sweep === handle) state.sweep = null; controls(); }
}
$('sweepButton').onclick = () => {
  try {
    const base = settings(), values = Object.fromEntries(new FormData($('sweepSettings')));
    runPreloader.dispose();
    return runSweep(sweepJobs(base, parseValues(values.sweepNoise), parseValues(values.sweepRoughness), parseValues(values.sweepSeeds, true)));
  } catch (error) { $('sweepStatus').textContent = `Sweep stopped: ${error.message}`; }
};
$('sweepCancel').onclick = () => state.sweep?.cancel();
$('loadSavedSweep').onclick = () => {
  const job = state.server?.savedSweep ?? state.server?.job;
  if (job?.mode === 'sweep' && job.next > 0) return runSweep(job.jobs, job.id);
};
const jsonValue = (_key, value) => ArrayBuffer.isView(value) ? Array.from(value) : typeof value === 'number' && !Number.isFinite(value) ? null : value;
$('exportJson').onclick = async () => {
  if (state.jsonExportWorker) return;
  const hasFrameGrid = state.frames.some(frame=>frame.grid);
  const schema = hasFrameGrid ? 'echomap-drf/7' : state.protocol?.echoSpline || state.sweepRuns.some(r=>r.protocol?.echoSpline) ? 'echomap-drf/6' : 'echomap-drf/5';
  const data = { schema, estimators: state.protocol, selectedMethod: state.method, displayInterpolation: $('showInterpolation')?.checked ? $('interpolationKind').value : 'off', toleranceM: 0.4, measurementBackend:state.scenario?.measurementBackend, measurementPreparationMs:state.scenario?.simulatorMs, provenance, units: { position: 'm', range: 'm', poseCovariance: 'm²', roughnessInput: 'deg', truthAngles: 'rad', D: '1/m²', A: '1/m²', Dbar: '1/m²', betaHat: 'dimensionless', time: 'snapshot index; physical dt unspecified' },
    grid: state.grid ? { ...state.grid, arrayOrder: 'iy*nx+ix; ascending y; cell centers' } : null,
    ...(hasFrameGrid ? { fieldGrid: 'Use each result frame’s grid for Dbar and betaHat (iy*nx+ix, ascending y, cell centers).' } : {}),
    input: state.scenario?.input ?? state.sweepRuns[0]?.input, measurement: state.scenario?.wire.slice(0, state.frames.length) ?? [], result: state.frames,
    evaluation: state.evaluations, truth: { role: 'evaluation only', wallModel: state.scenario?.wallModel, wallGeneration: state.scenario?.wallGeneration, walls: state.scenario?.walls ?? [], snapshots: state.scenario?.truth.slice(0, state.frames.length) ?? [] },
    sweep: { completeSeedResults: state.sweepRuns.map(({ final, ...run }) => run), aggregates: aggregateRuns(state.sweepRuns) } };
  if (!state.fieldViewBounds || !data.result.length) {
    download(new Blob([JSON.stringify(data, jsonValue)], { type: 'application/json' }), 'echomap-drf.json');
    return;
  }
  const button=$('exportJson'), generation=state.generation, frames=data.result.slice();
  const {nx,ny,domain}=state.grid, {band,perimeter}=data.input;
  let worker;
  try {
    worker=makeWorker('field');
    state.jsonExportWorker=worker;
    button.disabled=true;
    button.textContent=`Preparing full fields · 0 / ${frames.length}`;
    // Serialize each restored field separately so the full rasters never accumulate in memory.
    const header=JSON.stringify({...data,result:undefined},jsonValue);
    const parts=[header.slice(0,-1),',"result":['];
    await worker.request({type:'initDisplay',grid:{nx,ny,domain},numerical:{band,perimeter}});
    for (const [i,frame] of frames.entries()) {
      if (generation!==state.generation) return;
      const {grid,Dbar,betaHat,epsilonA}=await worker.request({type:'step',snapshot:data.measurement[i]});
      if (generation!==state.generation) return;
      parts.push(new Blob([i?',':'',JSON.stringify({...frame,grid,Dbar,betaHat,epsilonA},jsonValue)]));
      button.textContent=`Preparing full fields · ${i+1} / ${frames.length}`;
    }
    parts.push(']}');
    download(new Blob(parts,{type:'application/json'}),'echomap-drf.json');
  } catch (error) {
    if (generation===state.generation && error.message!=='Cancelled') notice(`JSON export failed: ${error.message}`);
  } finally {
    if (worker) {
      const index=state.workers.indexOf(worker);
      if (index!==-1) { worker.stop(); state.workers.splice(index,1); }
    }
    if (state.jsonExportWorker===worker) {
      state.jsonExportWorker=null;
      button.textContent='Download JSON';
      renderExportControls();
    }
  }
};
$('exportSourceSelect').onchange = renderExportControls;
$('exportCsv').onclick = () => {
  if ($('exportSourceSelect').value === 'sweep') {
    download(new Blob([sweepCsv(state.sweepRuns)], { type: 'text/csv;charset=utf-8' }), 'echomap-parameter-sweep.csv');
    return;
  }
  const protocol = state.protocol;
  const csvValue = value => /[\",\r\n]/.test(String(value)) ? '"'+String(value).replaceAll('"','""')+'"' : String(value);
  const rows=[];let header;
  const withSide=!!protocol.echoSpline?.id || protocol.guarded?.id==='echoSpline';
  const slam=Object.keys(protocol).filter(key=>isSplineSlam(protocol[key]?.id));
  const includeTrajectoryPose=slam.some(key=>['starts-and-echoes','starts-echoes-ap','anchor-echoes-and-direct-ranges','drive-sensors-echoes-and-direct-ranges'].includes(protocol[key].parameters?.poseInputs));
  const poseMetric=slam.length>0 && (includeTrajectoryPose || slam.some(key=>protocol[key].parameters?.knownStartVehicles==='all'
    || state.frames.some(f=>f.methods?.[key]?.knownStartsWorld?.length)) ? 'all' : 'nonreference');
  for (const method of Object.keys(protocol)) {
    const frames=state.frames.map(f=>({...f,candidates:f.methods[method].candidates,psptMs:f.methods[method].ms}));
    const lines=psptSnapshotCsv(frames,state.evaluations.map(e=>e.methods[method]),{includeInterpolation:true,includePose:poseMetric,includeTrajectoryPose}).replace(/^\ufeff/,'').trim().split('\r\n');
    header=lines[0].replace('pspt_ms','estimator_ms');
    const loaded = protocol[method], revision = loaded.revision ?? 'legacy-unversioned';
    const id=loaded.id??method;
    const side=withSide?[method==='echoSpline'?'left':'right']:[];
    rows.push(...lines.slice(1).map(line=>[id,...side,loaded.threshold,csvValue(loaded.tuning?.id??loaded.training??''),line,csvValue(revision)].join(',')));
  }
  download(new Blob(['\ufeffmethod,'+(withSide?'side,':'')+'selection_threshold,threshold_source,'+header+',implementation_revision\r\n'+rows.join('\r\n')+'\r\n'],{type:'text/csv;charset=utf-8'}),'echomap-method-comparison.csv');
};
$('exportPng').onclick = async () => {
  const button = $('exportPng'); button.disabled = true;
  try {
    const isSweep = $('exportSourceSelect').value === 'sweep', field = $('heatField').value;
    const blob = isSweep ? await sweepPng(aggregateRuns(state.sweepRuns)) : await (field === 'betaHat' ? contrastMap : densityMap).png();
    download(await png300dpi(blob), isSweep ? 'echomap-parameter-sweep-300dpi.png' : `echomap-drf-${field}-300dpi.png`);
  } catch (error) { notice(`PNG export failed: ${error.message}`); }
  finally { renderExportControls(); }
};
const chartResize = new ResizeObserver(() => { renderSelected({layoutOnly:true}); renderSweep(); });
chartResize.observe($('analysis-panel') ?? $('sweepPanel'));
chartResize.observe($('metricChart'));
chartResize.observe($('poseChart'));
const labelResize=new ResizeObserver(()=>{
  document.querySelectorAll('[data-full-method-label]').forEach(fitMethodLabel);
});
for(const section of document.querySelectorAll('#methodMetrics, .method-switch, .history-legend, .results-heading, .interpolation-controls'))labelResize.observe(section);
window.addEventListener('resize', () => { renderSelected(); renderSweep(); });
window.addEventListener('beforeunload', () => {
  runPreloader.dispose();
  state.deviceBenchmark?.cancel();
  for (const worker of state.workers) worker.detach ? worker.detach() : worker.stop();
  if (state.sweep?.detach) state.sweep.detach(); else state.sweep?.cancel();
});
const pageDefaults = {...DEFAULT_INPUT, ...PAPER_SETTINGS, scene:'layered',wallSide:'upper',route:'free',speedProfile:'variable',splineInitializer:spatialInitializer,
  vehicles:['127.0.0.1', 'localhost', '[::1]'].includes(location.hostname) ? 3 : 10};
let initialInput = normalizeInput(pageDefaults);
try {
  const hasSharedInput=location.hash.startsWith('#v1='),raw=hasSharedInput ? JSON.parse(decodeURIComponent(location.hash.slice(4))) : pageDefaults;
  if([raw.leftMethod,raw.rightMethod].some(id=>['pair-ridge','pair-gbdt'].includes(id))){
    for(const key of ['leftMethod','rightMethod'])
      if(['pair-ridge','pair-gbdt'].includes(raw[key]))raw[key]='pair-extra-trees';
    notice('This link now uses EchoSpline-ExtraTrees for pair selection.');
  }
  if([raw.leftMethod,raw.rightMethod].includes('spline-slam')){
    for(const key of ['leftMethod','rightMethod'])if(raw[key]==='spline-slam')raw[key]='spline-slam-range';
    const unsupported=raw.apMode && !['single','shadow','off'].includes(liveAPMode(raw.apMode));
    if(unsupported)delete raw.apMode;
    notice('This link now uses SLAM with inter-vehicle ranges.'+(unsupported?' The recorded AP layout is unavailable. APs are off.':''));
  }
  if(raw.slamVariant==='matching')raw.slamVariant='geometry';
  if(raw.leftSlamVariant==='matching')raw.leftSlamVariant='geometry';
  if(raw.apMode==='mobile'){
    delete raw.apMode;
    notice('This link uses a retired AP mode. APs are off. Select a fixed layout to enable them.');
  }
  initialInput=normalizeInput({...raw,splineInitializer:raw.splineInitializer??'common-tangent',scene:raw.scene === PAPER_SETTINGS.scene ? raw.scene : 'layered'});
  if(raw.apMode && raw.apMode!==initialInput.apMode && initialInput.apMode)notice('This link now uses one reading per vehicle and AP at each snapshot.');
  if(raw.rightMethod==='spline-cnn' || raw.leftMethod==='spline-cnn')notice('이전 EchoSpline-CNN 설정을 현재 EchoSpline-CNN으로 전환했습니다.');
  if(raw.rightMethod==='gbdt' || raw.leftMethod==='gbdt')notice('EchoSpline-GBDT 벽 높이 모델이 종료되어 비교 기법을 WM-P로 설정했습니다.');
  // Sample the full seed space on a fresh visit. A shared URL or reload replays its seed.
  if (!hasSharedInput) initialInput={...initialInput,seed:crypto.getRandomValues(new Uint32Array(1))[0]};
} catch (error) { notice(`Could not restore URL settings: ${error.message}`); }
if (location.search) {
  const sharedInterpolation = new URLSearchParams(location.search).get('interpolation');
  const selector = $('interpolationKind');
  // An explicit older link must reproduce the original map and score.
  const legacyLabel = new Map([['hermite','Gap Hermite'],['linear','Linear'],['centre','Centre spline']]).get(sharedInterpolation);
  if (legacyLabel) {
    const option = new Option(legacyLabel, sharedInterpolation);
    option.hidden = true;
    selector.add(option);
  }
  if (Array.from(selector.options).some(option => option.value === sharedInterpolation)) selector.value = sharedInterpolation;
  if (sharedInterpolation === 'off' || Array.from(selector.options).some(option => option.value === sharedInterpolation))
    $('showInterpolation').checked = sharedInterpolation !== 'off';
}
fillSettings(initialInput);
history.replaceState(null, '', `#v1=${encodeURIComponent(JSON.stringify(initialInput))}`);
(globalThis.__drfOffline ? Promise.resolve(globalThis.__drfOffline.metadata) : Promise.all([fetch(new URL('./provenance.json?v=20261127-field-prefetch', import.meta.url)).then(r => r.json()), fetch(new URL('./reference/octave/fixtures.json', import.meta.url)).then(r => r.json())]))
  .then(([p, f]) => { provenance = p; reference = f.statistics; $('provenanceCommit').textContent = `${p.baseCommit.slice(0, 8)}`;
    $('provenanceCore').textContent = `${p.coreHash.slice(0, 12)}`; renderSweep(); })
  .catch(error => notice(`Could not load validation metadata: ${error.message}`));
controls(); renderSelected();
const serverPage = location.protocol !== 'file:' && document.querySelector('meta[name="echomap-compute"]')?.content === 'server';
// The measured CPU/WebGPU policy runs in browser workers; persistent Node jobs remain opt-in.
const useComputeServer = serverPage && new URLSearchParams(location.search).get('compute') === 'server';
if (useComputeServer) {
  state.connecting = true; controls(); notice('Connecting to the compute server.');
  connectComputeServer().then(config => {
    state.server = config; state.connecting = false; controls();
    const active = config.job && !['done', 'cancelled', 'failed'].includes(config.job.status);
    notice(active ? `Press ${config.job.mode === 'sweep' ? 'Run sweep' : 'Run comparison'} to reconnect.`
      : 'Press Run comparison to start.');
  }).catch(error => {
    state.connecting = true; controls(); notice(`Compute server unavailable: ${error.message}. Reload after restarting the server.`);
  });
}

// Switching the displayed method never recomputes or mutates either estimator.
warmSelectedInput(initialInput);
for (const button of document.querySelectorAll('[data-method]')) button.onclick=()=>{state.method=button.dataset.method;map.fit();baselineMap.fit();renderSelected();};
$('newSeed').onclick=()=>{
  replaceSeed();
  form.dispatchEvent(new Event('change'));
};
$('shareButton').onclick=async()=>{
  try {
    const input={...(state.scenario?.input ?? settings())};
    const protocol=state.scenario&&state.protocol?state.protocol:echoProtocol(input);
    if(protocol.echoSpline && !input.leftMethod){
      // Old stored protocols predate tangent initialization and CNN residual blending.
      input.splineInitializer=protocol.echoSpline.parameters?.initializer??'range-rate';
      const right=protocol.guarded;
      if(input.splineInitializer!==spatialInitializer){delete input.mapCalibration;delete input.upperMapRevision;}
      if(right.id==='spline-cnn-fast'){
        input.cnnMapStride=right.mapUpdateStride??4;input.cnnResidualWeight=right.residualWeight??1;
      }else if(right.pairSelector){
        input.pairMapStride=right.mapUpdateStride??1;input.pairWarmupFrames=right.warmupFrames??0;
      }else if(isSplineSlam(right.id) && !input.slamVariant && !isFreeSlam(input)){
        if(usesUpperTrainedSlam(input)||layeredSlamMode(input)){
          delete input.slamMapStride;delete input.slamPoseSteps;
        }else{
          input.slamMapStride=right.mapUpdateStride;input.slamPoseSteps=right.parameters.poseSteps;
        }
        if(right.parameters.knownInitialHeading)input.slamInitialHeading=true;else delete input.slamInitialHeading;
        input.trajectory??='slam-curved';
      }
    }
    location.hash=`v1=${encodeURIComponent(JSON.stringify(input))}`;
    const shared = new URL(location.href);
    const interpolation = $('showInterpolation').checked ? $('interpolationKind').value : 'off';
    shared.searchParams.set('interpolation', interpolation);
    $('shareLink').value=shared.href;$('shareDialog').showModal();
    if(location.protocol==='file:') {$('shareStatus').textContent='This is a local file URL. Share the hosted page or downloaded JSON with collaborators.';return;}
    try {await navigator.clipboard.writeText(shared.href);$('shareStatus').textContent='Link copied. The seed and parameters are preserved.';}
    catch {$('shareStatus').textContent='Select and copy the link above.';}
  } catch(error) {notice(error.message);}
};
$('closeShare').onclick=()=>$('shareDialog').close();
for(const tab of document.querySelectorAll('[data-tab]')) tab.addEventListener('keydown',event=>{
  if(!['ArrowLeft','ArrowRight','Home','End'].includes(event.key))return;
  event.preventDefault();const tabs=[...document.querySelectorAll('[data-tab]')],i=tabs.indexOf(tab);
  const j=event.key==='Home'?0:event.key==='End'?tabs.length-1:(i+(event.key==='ArrowRight'?1:-1)+tabs.length)%tabs.length;
  tabs[j].click();tabs[j].focus();
});

$('analysisButton').onclick=()=>{$('analysisDialog').showModal();renderSelected();renderSweep();};
$('closeAnalysis').onclick=()=>$('analysisDialog').close();
// Native dialog backdrop events target the dialog, as does its inside padding.
// Require both ends of a primary click outside so dragging from a chart stays open.
{
  const dialog = $('analysisDialog');
  let startedOutside = false;
  const isBackdrop = event => {
    if (event.target !== dialog) return false;
    const { left, right, top, bottom } = dialog.getBoundingClientRect();
    return event.clientX < left || event.clientX > right || event.clientY < top || event.clientY > bottom;
  };
  dialog.addEventListener('pointerdown', event => {
    startedOutside = dialog.open && event.button === 0 && event.isPrimary !== false && isBackdrop(event);
  });
  dialog.addEventListener('click', event => {
    const dismiss = startedOutside && event.button === 0 && isBackdrop(event);
    startedOutside = false;
    if (dialog.open && dismiss) dialog.close();
  });
  dialog.addEventListener('pointercancel', () => { startedOutside = false; });
  dialog.addEventListener('close', () => { startedOutside = false; });
}
installSidebarControls();
