import {apLayouts,apPlans,measureAP} from './ap-ranges.mjs?v=20261214-drive';
import {createRng} from './rng.mjs';
import {driveStarts,measureDrive,usesDrive} from './drive-sensors.mjs';

export function usesAP(method,mode,variant='geometry'){
  return variant==='geometry' && !!mode && (method==='spline-slam' || method==='spline-slam-range' &&
    (mode==='single'||mode==='uniform24'||mode==='timed24'||apPlans[mode]?.limited===true));
}

// Starts are released only at t=1. Direct surveys V1, and drive-survey
// additionally measures the other starts with independent position errors.
// Input: current poses[V][2] in metres and unordered one-based pair IDs.
// Work O(V) for all starts, O(V²) for all direct ranges, O(V S) to check S wall spans.
export function measureSlamWire(wire, poses, {seed,sigmaD,slamInitialHeading,apMode,leftMethod,leftSlamVariant,slamVariant}, method, initialV1HeadingRad, previousPoses, spans, driveHeadings=[]) {
  // Acquire each requested survey once. receiverWire projects this union per lane.
  const ranged = [method,leftMethod].some(id=>id==='spline-slam-range'||usesDrive(id));
  const surveyed = method === 'spline-slam' || leftMethod === 'spline-slam';
  if (!ranged && !surveyed) return wire;
  const result = {t:wire.t, configs:wire.configs};
  const leftDrive=usesDrive(leftMethod),rightDrive=usesDrive(method);
  if (wire.t === 1) {
    if (ranged) result.slamAnchorStart = poses[0].slice();
    if(leftMethod==='drive-slam-survey'||method==='drive-slam-survey')
      result.slamDriveStarts=driveStarts(poses,seed);
    if (surveyed) result.slamKnownStarts = poses.map(p => p.slice());
    if ((method==='spline-slam-range'||leftMethod==='spline-slam-range') && slamInitialHeading === true) {
      if (!Number.isFinite(initialV1HeadingRad) || Math.abs(initialV1HeadingRad) > Math.PI)
        throw new RangeError('Missing or invalid V1 initial heading in the physical source');
      result.slamAnchorHeadingRad = initialV1HeadingRad;
    }
  }else if(leftDrive||rightDrive)result.slamDrive=measureDrive(poses,previousPoses,driveHeadings,seed,wire.t);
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
  const ranged = [method,leftMethod].some(id=>id==='spline-slam-range'||usesDrive(id));
  if (!ranged && method !== 'spline-slam' && leftMethod !== 'spline-slam') return scene;
  const driveHeadings=[];
  const wire = scene.wire.map((frame,k) => measureSlamWire(frame,
    frame.t === 1 || ranged || scene.input.apMode ? scene.truth[k].p : undefined,
    {...scene.input,leftMethod,leftSlamVariant,slamVariant,slamInitialHeading}, method,
    ranged && slamInitialHeading && frame.t === 1 ? v1InitialHeadingRad : undefined,
    scene.truth[k-1]?.p,scene.spans,driveHeadings));
  return {...scene, wire};
}

// Give each worker only its declared sensors, even when benchmark recordings
// store the union required to replay several receivers on the same physical scene.
export function receiverWire(snapshot, method, {slamInitialHeading=false,apMode,slamVariant,vehicles}={}) {
  const drive=usesDrive(method),ranged=method==='spline-slam-range'||drive;
  if (!ranged && method!=='spline-slam') return {t:snapshot.t,configs:snapshot.configs};
  // The comparison's left map may still need measured positions. Project before
  // posting to either SLAM worker, without even reading those position fields.
  const configs=snapshot.configs.map(({i,j,paths})=>({i,j,paths:paths.map(({dHat,sigmaD})=>
    sigmaD===undefined?{dHat}:{dHat,sigmaD})}));
  const result={t:snapshot.t,configs};
  if (snapshot.t===1) {
    if (ranged && snapshot.slamAnchorStart!==undefined) result.slamAnchorStart=snapshot.slamAnchorStart.slice();
    if (method==='drive-slam-survey') {
      const starts=snapshot.slamDriveStarts;
      if(!Array.isArray(starts)||starts.length<2||vehicles!=null && starts.length!==vehicles||
         starts.some(p=>!Array.isArray(p)||p.length!==2||!p.every(Number.isFinite)))
        throw new RangeError('Missing or invalid drive survey');
      result.slamDriveStarts=starts.map(([x,y])=>[x,y]);
    }
    if (ranged && !drive && slamInitialHeading===true && Object.hasOwn(snapshot,'slamAnchorHeadingRad')) {
      const angle=snapshot.slamAnchorHeadingRad;
      if (!result.slamAnchorStart || !Number.isFinite(angle) || Math.abs(angle)>Math.PI)
        throw new RangeError('Initial heading requires V1 start and one finite angle in radians');
      result.slamAnchorHeadingRad=angle;
    }
    if (!ranged && snapshot.slamKnownStarts!==undefined) result.slamKnownStarts=snapshot.slamKnownStarts.map(p=>p.slice());
  }else if(drive){
    const readings=snapshot.slamDrive;
    if(!Array.isArray(readings)||readings.length<2||vehicles!=null && readings.length!==vehicles)
      throw new RangeError('Missing drive sensor readings');
    result.slamDrive=readings.map(({speed,yawRate,headingRad})=>{
      if(!Number.isFinite(speed)||!Number.isFinite(yawRate)||
         headingRad!==undefined && (!Number.isFinite(headingRad)||Math.abs(headingRad)>Math.PI))
        throw new RangeError('Invalid drive sensor reading');
      return headingRad===undefined?{speed,yawRate}:{speed,yawRate,headingRad};
    });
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
