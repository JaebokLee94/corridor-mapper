import {hasDenseInitialEcho} from './general/dense-initial-echo.mjs';
import {slamWallReadout} from '../slam-wall-continuity.mjs';
import {receiverWire} from '../slam-measurements.mjs';
import {signalWallArm} from '../near-echo-revision.mjs?v=20261214-ap-visibility&accuracy=20261212&pose=echo-gru1&wall=free-range1';

// Load only the wall ensemble selected for this receiver.
async function signalWeights(direct,vehicles) {
  const arm = signalWallArm(direct ? 'spline-slam-range' : 'spline-slam',vehicles);
  if (arm === 'plus') return (await import('./general/formation/signals-plus-weights.mjs')).default;
  throw new RangeError('Unsupported random wall model');
}

const point = p => Array.isArray(p) && p.length === 2 && Number.isFinite(p[0]) && Number.isFinite(p[1]);
const reading = value => value && Number.isFinite(value.dHat) &&
  (value.sigmaD === undefined || (Number.isFinite(value.sigmaD) && value.sigmaD >= 0));

function validatePairs(rows, vehicles, direct) {
  if (!Array.isArray(rows)) throw new RangeError('Expected measured vehicle pairs.');
  const pairs = new Set();
  for (const row of rows) {
    const {i, j} = row ?? {}, a = Math.min(i, j), b = Math.max(i, j), key = a * vehicles + b;
    if (!Number.isInteger(i) || !Number.isInteger(j) || a < 1 || b > vehicles || a === b || pairs.has(key)) {
      throw new RangeError('Invalid or repeated vehicle pair.');
    }
    if (direct ? !reading(row) : !Array.isArray(row.paths) || !Array.from(row.paths).every(reading)) {
      throw new RangeError('Invalid range measurement.');
    }
    pairs.add(key);
  }
}

// Surveyed starts and current bistatic ranges (m) -> world poses [vehicles,2]
// and supported wall polylines. No post-start world poses enter this receiver.
export async function createUpperTrained({vehicles, direct, forward = false, general = false, independent = false, refitted = false, spaced = false, directRefit = false, randomTenRefit = true, closeFleet = false, independentMotionFit = false, temporalRangeFit = false, denseEchoRecovery = null, randomPoseReadout = false, randomWallReadout = null, jointRangeFit = false, wallMode = null, sigmaD = .4, finalT = 100}) {
  if (vehicles !== 3 && vehicles !== 10) throw new RangeError('Upper-wall training supports 3 or 10 vehicles.');
  if (!Number.isInteger(finalT) || finalT < 1 || finalT > 100) throw new RangeError('Upper-wall training supports 1–100 snapshots.');
  if (!Number.isFinite(sigmaD) || sigmaD < 0) throw new RangeError('Invalid range standard deviation.');
  const module = spaced
    ? (direct ? await import('./general/spaced-direct/receiver.mjs?v=20261214-ap-visibility') : await import('./general/spaced-echo/receiver.mjs?v=20261208-upper-map-speed'))
    : refitted && (wallMode==='upper' || wallMode==='random')
    ? (direct ? await import('./general/upper-v3-direct/receiver.mjs?v=20261208-upper-map-speed') : await import('./general/upper-v3-echo/receiver.mjs?v=20261208-upper-map-speed'))
    : independent && (wallMode==='upper' || wallMode==='random') ? await import('./general/independent/receiver.mjs?v=20261208-upper-map-speed') : wallMode ? await import('./general/layered/receiver.mjs?v=20261208-upper-map-speed') : general
    ? await import('./general/ensemble/receiver.mjs')
    : forward
    ? (direct ? await import('./forward/direct/upper-direct.mjs') : await import('./forward/nodirect/receiver.mjs'))
    : (direct ? await import('./direct/upper-direct.mjs') : await import('./nodirect/receiver.mjs'));
  // A micrometre floor keeps the direct-range projection well-defined for an exact range.
  const curveMethod = direct ? 'spline-slam-range' : 'spline-slam';
  // Only this calibrated route consumes the distilled weights. Other receivers
  // keep their original loading cost and synchronous createRecovery factory.
  const randomTenCorrection = spaced && direct && directRefit && randomTenRefit && wallMode === 'random' && vehicles === 10
    ? (await import('./general/spaced-direct/student-receiver.mjs')).createRandomTenCorrection()
    : null;
  // The lateral model was evaluated for ten vehicles on the two near-wall curved routes.
  // Keep its weights out of other routes and historical motion revisions.
  const echoFrame = independentMotionFit && !direct
    ? (await import('./general/independent-echo/fusion.mjs?v=20261209-shared-compute')).createEchoFrameReader(vehicles)
    : undefined;
  const lateralCorrection = spaced && !direct && closeFleet === true && vehicles === 10 && (wallMode === 'upper' || wallMode === 'random')
    ? (await import('./general/spaced-echo/formation/index.mjs?v=20261209-shared-compute')).createFormationRefiner({
        mode:curveMethod, wallMode, vehicles, closeFleetMotionRevision:closeFleet, echoFrame
      })
    : null;
  let independentObserver = independentMotionFit && direct
    ? await (await import('./general/spaced-direct/independent/index.mjs?v=20261214-ap-visibility')).createIndependentDirect(vehicles, wallMode)
    : null;
  let learnedPose, jointPose;
  if (temporalRangeFit && independentObserver) {
    const {createDirectRefinement} = await import('./general/temporal-direct/index.mjs?v=20261214-ap-visibility');
    const survey = independentObserver, pose = createDirectRefinement({vehicles,route:wallMode});
    if (jointRangeFit && pose) {
      const {JointDirect} = await import('./general/temporal-direct/joint.mjs?v=20261214-ap-visibility');
      learnedPose = pose;
      jointPose = new JointDirect(vehicles, wallMode);
    }
    independentObserver = {
      step(wire,base) {
        const registered = survey.step(wire,base);
        return registered && pose ? pose.step(wire,registered) : registered;
      },
      map: survey.map
    };
  }
  let estimator = await module.createRecovery({buildWall:!temporalRangeFit || direct, vehicles, mode:curveMethod, wallMode, directRefit, randomTenCorrection, lateralCorrection, independentObserver, sigmaD:Math.max(1e-6,sigmaD), finalT});
  let makeIndependentRecovery;
  if (independentMotionFit && !direct) {
    const {refineIndependentEcho} = await import('./general/independent-echo/receiver.mjs?v=20261214-ap-visibility');
    if (temporalRangeFit && denseEchoRecovery === 'independent-pose-wall') {
      const native = estimator;
      makeIndependentRecovery = () => refineIndependentEcho(native, {vehicles, wallMode, finalT, echoFrame});
    }
    estimator = refineIndependentEcho(estimator, {vehicles, wallMode, finalT, buildWall:!temporalRangeFit, echoFrame});
    if (temporalRangeFit) {
      const {refinePairEcho} = await import('./general/pair-echo/receiver.mjs?v=20261209-shared-compute');
      estimator = await refinePairEcho(estimator, {vehicles, wallMode, finalT, echoFrame});
    }
  }
  // Archived and mixed-hypothesis readouts do not declare a single source per side.
  const readWall = wallMode ? slamWallReadout(wallMode) : null;
  let temporalWall = temporalRangeFit
    ? await (await import('./general/temporal-wall/index.mjs?v=20261214-ap-visibility')).createTemporalWall({vehicles,wallMode,direct})
    : null;
  const reportPositions = randomPoseReadout && !direct && vehicles === 10 && wallMode === 'random' && finalT === 100
    ? (await import('./general/random-echo-ten/receiver.mjs')).createRandomEchoReadout(vehicles)
    : null;
  // Project only reflected lengths into a second receiver. Its estimated
  // initial formation comes from the anchor-only Direct run at t=1.
  let crossWall;
  if (['cross-dominant','field-full','field-formation','field-drift','field-omit','field-signals'].includes(randomWallReadout) && direct && jointRangeFit &&
      wallMode === 'random' && vehicles === 10 && finalT === 100 && sigmaD === .4) {
    const {createCrossWall} = await import('./general/cross-wall.mjs');
    crossWall = createCrossWall(await createUpperTrained({
      vehicles, direct:false, general:true, independent:true, spaced:true, closeFleet:true,
      independentMotionFit:true, temporalRangeFit:true, wallMode, sigmaD, finalT
    }));
  }
  // Keep the operating point of the archived motion model under the new readout.
  const signals = randomWallReadout === 'field-signals';
  const jointCov = randomWallReadout === 'field-jointcov' && !!reportPositions && sigmaD === .4;
  const omit = jointCov || signals || randomWallReadout === 'field-omit';
  const motionReadout = omit
    ? ((direct ? vehicles === 10 : vehicles === 3) ? 'field-drift' : 'field-directional')
    : randomWallReadout;
  const drift = motionReadout === 'field-drift' &&
    (direct ? (vehicles === 10 ? !!crossWall : jointRangeFit) : (vehicles === 3 || !!reportPositions));
  const directional = motionReadout === 'field-directional' &&
    ((direct && vehicles === 3 && jointRangeFit) || (!direct && vehicles === 10 && reportPositions));
  let formation,fieldArm=randomWallReadout;
  if (drift || directional || (randomWallReadout === 'field-formation' && crossWall)) {
    const {createFormationUpdate} = await import('./general/formation/receiver.mjs?v=signals1');
    const model = drift ? (await import('./general/formation/drift-weights.mjs')).default
      : directional ? (await import('./general/formation/motion-weights.mjs')).default : undefined;
    formation = createFormationUpdate(vehicles,model,direct,drift,
      signals ? await signalWeights(direct,vehicles)
        : omit ? (await import('./general/formation/omit-weights.mjs')).default : null);
    fieldArm = direct ? (vehicles === 10 ? 'field-full' : 'field-bounded') : 'field-adaptive';
  }
  const refineWall = fieldArm?.startsWith('field-') && wallMode === 'random' &&
      finalT === 100 && sigmaD === .4 && (fieldArm === 'field-adaptive' || fieldArm === 'field-bounded' || crossWall)
    ? (await import('./general/random-field/receiver.mjs?v=formation1')).createRandomField(vehicles,direct,fieldArm,formation)
    : null;
  // The frozen joint update consumes the existing echo-only receiver's
  // reported positions and map. No corrected output enters that receiver.
  let refineJoint;
  if (jointCov && refineWall) {
    const {createCoupled} = await import('./general/formation/jointcov/coupled.mjs');
    const {prior,net} = (await import('./general/formation/jointcov/weights.mjs')).default;
    refineJoint = createCoupled(10,false,'hybrid',prior.echo10,net);
  }
  let lastT = 0, anchor, starts, lastCurves, echoRecovery;
  return {step(input) {
    const t = input.t;
    if (t !== lastT + 1 || t > finalT) throw new RangeError('Expected a consecutive snapshot in the configured horizon.');
    if (t === 1) {
      if (direct) {
        if (!point(input.slamAnchorStart) || (!general && (!Number.isFinite(input.slamAnchorHeadingRad) || Math.abs(input.slamAnchorHeadingRad) > Math.PI))) {
          if (general) throw new RangeError('Direct requires the V1 starting position.');
          throw new RangeError('Direct requires the V1 initial position and heading in radians.');
        }
      } else if (!Array.isArray(input.slamKnownStarts) || input.slamKnownStarts.length !== vehicles ||
          !Array.from(input.slamKnownStarts).every(point)) {
        throw new RangeError('Expected one surveyed initial position for every vehicle.');
      }
    } else if (Object.hasOwn(input, direct ? 'slamAnchorStart' : 'slamKnownStarts') ||
        (direct && Object.hasOwn(input, 'slamAnchorHeadingRad'))) {
      throw new RangeError('Initial survey is accepted only at snapshot 1.');
    }
    validatePairs(input.configs, vehicles, false);
    if (direct) validatePairs(input.slamDirectRanges ?? [], vehicles, true);
    const wire = receiverWire(input, curveMethod, {slamInitialHeading: direct && !general});
    if (direct) wire.slamDirectRanges ??= [];
    if (t === 1) {
      starts = wire.slamKnownStarts;
      anchor = direct ? wire.slamAnchorStart : starts[0];
      if (denseEchoRecovery && temporalRangeFit && independentMotionFit && !direct) {
        echoRecovery = 'temporal';
        if (hasDenseInitialEcho(wire, sigmaD)) {
          if (makeIndependentRecovery) estimator = makeIndependentRecovery();
          temporalWall = null;
          echoRecovery = denseEchoRecovery;
        }
        makeIndependentRecovery = undefined;
      }
    }
    const estimate = estimator.step(wire);
    const continuous = readWall?.(estimate) ?? estimate;
    const preliminary = temporalWall?.step(wire,continuous) ?? continuous;
    const native = jointPose?.step(wire, preliminary, learnedPose.chart) ?? preliminary;
    const map = crossWall ? crossWall(wire, native) : native;
    const reported = reportPositions ? {...map,estimatedPoses:reportPositions(map.estimatedPoses,wire.configs)} : map;
    const fitted = refineWall ? refineWall(wire,reported) : reported;
    const raw = refineJoint ? refineJoint(wire,fitted) : fitted;
    const mapUpdated = raw.curves !== lastCurves && (t > 1 || raw.curves.length > 0);
    lastCurves = raw.curves;
    lastT = t;
    return {t, curveMethod, candidates: [], posePopulation: 'all', ...raw,
      mapUpdated, ...(echoRecovery ? {echoRecovery} : {}),
      anchorWorld: anchor.slice(), ...(direct ? {ambiguous: true} : {knownStartsWorld: starts.map(p => p.slice())})};
  }};
}
