import {apLayouts,apPlans,measureAP} from './ap-ranges.mjs?v=20261214-recover';
import {createRng} from './rng.mjs';

export function usesAP(method,mode,variant='geometry'){
  return variant==='geometry' && !!mode && (method==='spline-slam' || method==='spline-slam-range' &&
    (mode==='single'||mode==='uniform24'||mode==='timed24'||apPlans[mode]?.limited===true));
}

// Surveyed starts are released only at t=1. The direct-range receiver gets
// V1 alone, plus independently measured one-way distances for current pairs.
// Input: current poses[V][2] in metres and unordered one-based pair IDs.
// Work O(V) for all starts, O(V²) for all direct ranges, O(V S) to check S wall spans.
export function measureSlamWire(wire, poses, {seed,sigmaD,slamInitialHeading,apMode,leftMethod,leftSlamVariant,slamVariant}, method, initialV1HeadingRad, previousPoses, spans) {
  // Acquire each requested survey once. receiverWire projects this union per lane.
  const ranged = method === 'spline-slam-range' || leftMethod === 'spline-slam-range';
  const surveyed = method === 'spline-slam' || leftMethod === 'spline-slam';
  if (!ranged && !surveyed) return wire;
  const result = {t:wire.t, configs:wire.configs};
  if (wire.t === 1) {
    if (ranged) result.slamAnchorStart = poses[0].slice();
    if (surveyed) result.slamKnownStarts = poses.map(p => p.slice());
    if (ranged && slamInitialHeading === true) {
      if (!Number.isFinite(initialV1HeadingRad) || Math.abs(initialV1HeadingRad) > Math.PI)
        throw new RangeError('Missing or invalid V1 initial heading in the physical source');
      result.slamAnchorHeadingRad = initialV1HeadingRad;
    }
  }
  const leftAP=usesAP(leftMethod,apMode,leftSlamVariant),rightAP=usesAP(method,apMode,slamVariant);
  if(leftAP||rightAP){
    const includeFirst=leftAP&&leftMethod==='spline-slam-range' || rightAP&&method==='spline-slam-range';
    result.slamAP=measureAP(apLayouts[apMode],poses,wire.t,seed,sigmaD,apPlans[apMode],includeFirst,previousPoses,spans);
  }
  if (ranged) result.slamDirectRanges = wire.configs.map(({i,j}) => {
    const a = poses[i - 1], b = poses[j - 1];
    const noise = createRng(seed, 'direct-range', wire.t, i, j).normal();
    return {i, j, dHat: Math.hypot(a[0]-b[0], a[1]-b[1]) + sigmaD*noise, sigmaD};
  });
  return result;
}

// Attach the selected sensors after reading physical paths from a cache or DGX.
export function withSlamMeasurements(scene, method, {leftMethod,leftSlamVariant,slamVariant,slamInitialHeading=false,v1InitialHeadingRad}={}) {
  const ranged = method === 'spline-slam-range' || leftMethod === 'spline-slam-range';
  if (!ranged && method !== 'spline-slam' && leftMethod !== 'spline-slam') return scene;
  const wire = scene.wire.map((frame,k) => measureSlamWire(frame,
    frame.t === 1 || ranged || scene.input.apMode ? scene.truth[k].p : undefined,
    {...scene.input,leftMethod,leftSlamVariant,slamVariant,slamInitialHeading}, method,
    ranged && slamInitialHeading && frame.t === 1 ? v1InitialHeadingRad : undefined,
    scene.input.apMode==='timed24' && k ? scene.truth[k-1].p : undefined,scene.spans));
  return {...scene, wire};
}

// Give each worker only its declared sensors, even when benchmark recordings
// store the union required to replay several receivers on the same physical scene.
export function receiverWire(snapshot, method, {slamInitialHeading=false,apMode,slamVariant}={}) {
  const ranged=method==='spline-slam-range';
  if (!ranged && method!=='spline-slam') return {t:snapshot.t,configs:snapshot.configs};
  // The comparison's left map may still need measured positions. Project before
  // posting to either SLAM worker, without even reading those position fields.
  const configs=snapshot.configs.map(({i,j,paths})=>({i,j,paths:paths.map(({dHat,sigmaD})=>
    sigmaD===undefined?{dHat}:{dHat,sigmaD})}));
  const result={t:snapshot.t,configs};
  if (snapshot.t===1) {
    if (ranged && snapshot.slamAnchorStart!==undefined) result.slamAnchorStart=snapshot.slamAnchorStart.slice();
    if (ranged && slamInitialHeading===true && Object.hasOwn(snapshot,'slamAnchorHeadingRad')) {
      const angle=snapshot.slamAnchorHeadingRad;
      if (!result.slamAnchorStart || !Number.isFinite(angle) || Math.abs(angle)>Math.PI)
        throw new RangeError('Initial heading requires V1 start and one finite angle in radians');
      result.slamAnchorHeadingRad=angle;
    }
    if (!ranged && snapshot.slamKnownStarts!==undefined) result.slamKnownStarts=snapshot.slamKnownStarts.map(p=>p.slice());
  }
  if (usesAP(method,apMode,slamVariant)) {
    const {ranges}=snapshot.slamAP??{},count=apLayouts[apMode]?.length;
    const columns=apPlans[apMode]?4:3;
    if(!count||!Array.isArray(ranges)||ranges.some(r=>!Array.isArray(r)||r.length!==columns||
       !r.every(Number.isFinite)||!Number.isInteger(r[1])||r[1]>=0||r[1]<-count))
      throw new RangeError('Missing or incompatible AP measurements');
    // Only Direct needs AP ranges during the initial survey.
    const directSurvey=!ranged && snapshot.t===1 && Object.hasOwn(snapshot,'slamDirectRanges');
    result.slamAP={ranges:directSurvey ? [] : ranges.map(r=>r.slice())};
  }
  if (ranged && snapshot.slamDirectRanges!==undefined)
    result.slamDirectRanges=snapshot.slamDirectRanges.map(({i,j,dHat,sigmaD})=>({i,j,dHat,sigmaD}));
  return result;
}
