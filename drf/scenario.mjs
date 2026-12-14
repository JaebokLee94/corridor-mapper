import {upperRouteRevision,usesUpperRouteModel} from './upper-route-revision.mjs?v=20261207-spaced-fit';
/** Truth-side simulator. Units: m and rad; no estimator output is read here.
 * Input: experiment settings. Output: truth and a separately copied measurement wire.
 * C = V(V-1)/2 unordered Tx/Rx pairs, V in [2,20].
 * Work per snapshot: O(C * (wall cells + emitted paths * visibility cost)).
 */
import { createWalls, sampleWalls, createTwoLayerWallModel, evaluateCentre, evaluateWall,
  twoLayerWallSpans, twoLayerWallBounds } from './wall.mjs?v=20261022-independent2';
import { specularPoints } from './specular.mjs?v=20261002-model8';
import { diffuseProfile, sampleDiffuse } from './diffuse.mjs?v=20261002-model8';
import { createRng } from './rng.mjs';
import { createUpperVariedRoute, UPPER_VARIED_ROUTE } from './upper-varied-route.mjs';
import {apLayouts} from './ap-ranges.mjs?v=20261214-drive';
import {freePoses} from './free-route.mjs?v=20261214-drive';
import {layeredForwardPose} from './layered-forward-route.mjs?v=20261214-drive';
import {createGeneralForwardRoute, GENERAL_FORWARD_ROUTE} from './general-forward-route.mjs';
import { createUpperForwardRoute, UPPER_FORWARD_ROUTE } from './upper-forward-route.mjs?v=20261214-drive';
import { makeWire } from './wire.mjs';
import { measureSlamWire } from './slam-measurements.mjs?v=20261214-drive';
import {measureDrive,usesDrive} from './drive-sensors.mjs';

import { PAPER_SETTINGS, PAPER_DOMAIN, wallEndProgress, freeRouteRevision, fleetMotionRevision, closeFleetMotionRevision, usesCloseFleet } from './paper-preset.mjs?v=20261214-drive';

export const DEFAULT_INPUT = Object.freeze({
  scene: 'layered', wallSide: 'both', vehicles: 10, snapshots: 120, sigmaP: 0, sigmaD: 0.4,
  sigmaM: 6, deltaM: 20, sigmaDGeometry: 0.33, deltaD: 4,
  roughness: 2, lambda0: 10, cellStep: 0.02, resolution: 0, specular: true,
  grid: 150, band: 4, perimeter: 'exact', seed: 1,
});
export function normalizeInput(raw = {}) {
  const p = {};
  for (const key of Object.keys(DEFAULT_INPUT)) p[key] = raw[key] ?? (raw.scene === PAPER_SETTINGS.scene ? PAPER_SETTINGS[key] : undefined) ?? DEFAULT_INPUT[key];
  for (const key of ['vehicles', 'snapshots', 'sigmaP', 'sigmaD', 'sigmaM', 'deltaM', 'sigmaDGeometry', 'deltaD', 'roughness', 'lambda0', 'cellStep', 'resolution', 'grid', 'seed']) {
    p[key] = Number(p[key]);
    if (!Number.isFinite(p[key])) throw new Error(`${key}: finite number required`);
  }
  if (p.scene==='layered' && p.wallSide==='upper' && raw.speedProfile!=null) {
    if (!['native','variable'].includes(raw.speedProfile)) throw new RangeError('Unknown upper-wall speed profile');
    if (raw.speedProfile==='variable') p.speedProfile='variable';
  }
  if (raw.route!=='free' && raw.driveToWallEnd===true && ['layered',PAPER_SETTINGS.scene].includes(p.scene)) p.driveToWallEnd=true;
  if (p.scene==='layered' && raw.drivePastEnds===true) p.drivePastEnds=true;
  if (p.driveToWallEnd && raw.driveFromEntrance===true) p.driveFromEntrance=true;
  if (p.driveFromEntrance && p.scene==='layered'
    && (raw.fleetMotionRevision===fleetMotionRevision || p.wallSide==='upper' && usesCloseFleet(raw.fleetMotionRevision))
    && (p.wallSide!=='upper' || raw.route==='straight' || raw.routeRevision===upperRouteRevision)) p.fleetMotionRevision=raw.fleetMotionRevision;
  if (p.driveFromEntrance && p.scene==='layered' && p.wallSide==='upper' && raw.route!=='straight' && usesUpperRouteModel(raw.routeRevision)) p.routeRevision=raw.routeRevision;
  if (p.scene==='layered' && raw.wallLengthM!=null) {
    if (Number(raw.wallLengthM)!==100) throw new RangeError('The simulator wall spans 0–100 m');
    p.wallLengthM=100;
  }
  // The physical route travels in experiment settings and has its own raw-cache key.
  if (raw.trajectory != null && !['slam-curved','slam-forward-straight','slam-layered-forward','slam-layered-straight','slam-layered-random','slam-layered-free',UPPER_VARIED_ROUTE,UPPER_FORWARD_ROUTE,GENERAL_FORWARD_ROUTE].includes(raw.trajectory)) throw new Error('Unknown vehicle trajectory');
  if (['slam-layered-forward','slam-layered-straight','slam-layered-random'].includes(raw.trajectory) &&
      (p.scene!=='layered' || raw.trajectory==='slam-layered-straight' && (raw.route!=='straight'||p.wallSide!=='upper') || raw.trajectory==='slam-layered-random' && (raw.route!=='random'||p.wallSide!=='upper')))
    throw new RangeError('The selected SLAM trajectory requires a matching corridor configuration.');
  if (raw.trajectory==='slam-layered-free' && raw.route!=='free')
    throw new RangeError('Free SLAM requires the free route.');
  if (raw.trajectory != null) p.trajectory = raw.trajectory;
  else if ([raw.leftMethod,raw.rightMethod].some(id=>id==='spline-slam'||id==='spline-slam-range'||usesDrive(id))) p.trajectory = 'slam-curved';
  if (seededRoutes.has(p.trajectory) && (p.scene!==PAPER_SETTINGS.scene || p.wallSide!=='upper' || ![3,10].includes(p.vehicles) || p.snapshots>100))
    throw new Error('The varied upper-wall route supports paper-upper, 3 or 10 vehicles and up to 100 snapshots');
  // Physical acquisition capability travels to caches and DGX. Older runs keep
  // exactly their previous physical frame schema, even for the same curved route.
  if (raw.route!=='free' && p.trajectory && raw.requireInitialV1Heading===true) p.requireInitialV1Heading=true;
  if (raw.route != null && raw.route !== '') {
    if (!['straight','random','free'].includes(raw.route) || p.scene !== 'layered' || p.wallSide !== 'upper')
      throw new Error('These routes are available for the layered upper wall');
    p.route = raw.route;
    if(p.route==='free'){
      if(raw.freeRouteRevision!=null){
        if(raw.freeRouteRevision!==freeRouteRevision)throw new RangeError('Unknown free route revision');
        p.freeRouteRevision=freeRouteRevision;
      }
      p.wallLengthM=100;
      p.fleetMotionRevision=closeFleetMotionRevision;
      p.routeRevision=upperRouteRevision;
      if(p.trajectory)p.trajectory='slam-layered-free';
    }
  }
  if(raw.apMode!=null && raw.apMode!=='off'){
    if(typeof raw.apMode!=='string'||!Object.hasOwn(apLayouts,raw.apMode))throw new RangeError('Unknown AP mode');
    const straight=p.route==='straight' && (raw.apMode==='single'||raw.apMode==='shadow');
    if((!straight && p.freeRouteRevision!==freeRouteRevision) || ![3,10].includes(p.vehicles) || p.snapshots!==100)
      throw new RangeError('APs require the random or straight upper-wall route, 3 or 10 vehicles and 100 snapshots.');
    p.apMode=raw.apMode;
  }
  p.band = p.band === 'full' ? 'full' : Number(p.band);
  p.specular = p.specular === true || p.specular === 'true';
  if (!['layered', 'reference', 'random', PAPER_SETTINGS.scene].includes(p.scene)) throw new Error('Unknown corridor scene');
  if (!['both', 'upper', 'lower'].includes(p.wallSide)) throw new Error('Wall side must be both, upper or lower');
  if (p.scene === PAPER_SETTINGS.scene && p.wallSide !== 'upper') throw new Error('The straight-route upper-wall experiment requires the upper wall');
  if (!Number.isInteger(p.vehicles) || p.vehicles < 2 || p.vehicles > 20 || !Number.isInteger(p.snapshots) || p.snapshots < 1 || p.snapshots > 120)
    throw new Error('Reference trajectories support 2–20 vehicles and 1–120 snapshots');
  if (![100, 150, 200].includes(p.grid) || ![3, 4, 5, 'full'].includes(p.band) || !['exact', 'ramanujan'].includes(p.perimeter))
    throw new Error('Unsupported numerical setting');
  if (p.sigmaP < 0 || p.sigmaD < 0 || p.sigmaP > 2 || p.sigmaD > 2 || p.sigmaP + p.sigmaD === 0)
    throw new Error('Position and range SD must be within 0–2 m, with at least one greater than zero.');
  if (p.roughness < 0 || p.roughness > 20 || p.lambda0 < 0 || p.lambda0 > 30 || p.cellStep < 0.005 || p.cellStep > 0.2 || p.resolution < 0 || p.resolution > 2)
    throw new Error('Scattering settings are outside the supported range');
  if (!Number.isInteger(p.seed) || p.seed < 0 || p.seed > 0xffffffff) throw new Error('Seed must be a uint32');
  if (p.sigmaM < 0 || p.sigmaM > 12 || p.sigmaDGeometry < 0 || p.sigmaDGeometry > 3
    || p.deltaM < 4 || p.deltaM > 60 || p.deltaD < 1 || p.deltaD > 20)
    throw new Error('Geometry limits: wall-shape amplitude 0–12 m, spacing 4–60 m; perturbation amplitude 0–3 m, spacing 1–20 m.');
  return p;
}
// Keep receiver IDs out of the physical cache and DGX requests. Only the local
// measurement stage needs both IDs, plus a survey heading for archived Direct runs.
function needsHeading(raw) {
  return raw.route!=='free' && raw.slamInitialHeading===true &&
    (raw.leftMethod==='spline-slam-range' || raw.rightMethod==='spline-slam-range');
}
export function measurementInput(input,raw={}) {
  return {...input,leftMethod:raw.leftMethod,rightMethod:raw.rightMethod,
    leftSlamVariant:raw.leftSlamVariant,slamVariant:raw.slamVariant,slamInitialHeading:needsHeading(raw)};
}
// Archived layered inputs predate the explicit 100 m wall span.
export const LAYERED_DOMAIN = Object.freeze([0, 80, -20, 50]);
export const layeredDomain = input => input.wallLengthM===100 ? PAPER_DOMAIN : LAYERED_DOMAIN;
const LATERAL_AMPLITUDE = 2, VERTICAL_CLEARANCE = 1;
// Every vehicle stays within midpoint ±2 m. A 6 m gap leaves ≥1 m on
// either side for every phase, including between snapshots (truth poses).
const MIN_VERTICAL_GAP = 2 * (LATERAL_AMPLITUDE + VERTICAL_CLEARANCE);
const seededRoutes = new Map([
  [GENERAL_FORWARD_ROUTE, {create:createGeneralForwardRoute, cache:new WeakMap()}],
  [UPPER_VARIED_ROUTE, {create:createUpperVariedRoute, cache:new WeakMap()}],
  [UPPER_FORWARD_ROUTE, {create:createUpperForwardRoute, cache:new WeakMap()}],
]);
// Geometry may round-trip through a cache or a live DGX request. Keep future motion
// out of its serialized fields. Regenerate the same truth-side plan on first use.
function physicalRoute(wallModel,trajectory) {
  const {create,cache}=seededRoutes.get(trajectory);
  if (!cache.has(wallModel)) cache.set(wallModel,create(wallModel.seed,wallModel));
  return cache.get(wallModel);
}
/** Truth-only rejection against the fixed supported fleet, independent of V/T,
 * noise and estimator settings. Clearance is vertical at each pose's x, like W.
 * Work O(attempts*(spans*log(spans) + 20*120)); attempts are bounded.
 * Accepted statistics are conditional on this protocol, not iid Gaussian walls. */
export function createSceneGeometry(input) {
  const wallSide = input.wallSide ?? 'both', activeWalls = wallSide === 'both' ? [0, 1] : [wallSide === 'lower' ? 0 : 1];
  const paper = input.scene === PAPER_SETTINGS.scene, domain = paper ? PAPER_DOMAIN : layeredDomain(input);
  if (!paper && input.scene !== 'layered') {
    const spans = createWalls(input).filter(span => activeWalls.includes(span.wall));
    return { spans, walls: sampleWalls(spans, 0.1), wallModel: null, domain: [0, 60, 0, 30], wallGeneration: input.trajectory ? {trajectory: input.trajectory} : null };
  }
  const independentFleet=wallSide==='upper' && input.fleetMotionRevision===closeFleetMotionRevision;
  const wallFloor=independentFleet?7:domain[2];
  const fastDrive=input.driveToWallEnd, rejections = [];
  // Preserve accepted seed maps. Only exhausted draws use route-aware placement.
  const originalAttempts = 256;
  for (let attempt = 0; attempt < 2 * originalAttempts; attempt++) {
    const recover = attempt >= originalAttempts;
    const wallModel = createTwoLayerWallModel({ ...input, wallSide, L: domain[1], attempt,
      independent: wallSide === 'both', minWidth: MIN_VERTICAL_GAP });
    if (!paper && fastDrive) wallModel.driveToWallEnd=true;
    if(input.driveFromEntrance)wallModel.driveFromEntrance=true;
    let bounds = twoLayerWallBounds(wallModel);
    const reasons = [];
    if (wallSide === 'both' && !(bounds.minWidth > MIN_VERTICAL_GAP)) reasons.push('passage-width');
    if (recover) {
      // A vertical translation fits the original spline whenever its height fits the domain.
      let shift = Math.max(wallFloor - bounds.ymin, Math.min(0, domain[3] - bounds.ymax));
      if(independentFleet && shift && bounds.ymax-bounds.ymin<domain[3]-wallFloor){
        const free=domain[3]-wallFloor-(bounds.ymax-bounds.ymin);
        shift=wallFloor-bounds.ymin+free*createRng(input.seed,'upper wall recovery offset',attempt).uniform();
      }
      if (shift && bounds.ymax - bounds.ymin < domain[3] - wallFloor) {
        wallModel.baseline += shift;
        bounds = twoLayerWallBounds(wallModel);
      }
    }
    if (bounds.ymin < wallFloor || bounds.ymax > domain[3]) reasons.push('domain');
    let minVehicleClearance = Infinity;
    for (let t = 1; !independentFleet && !(recover && paper) && t <= 120; t++) {
      if (!recover && minVehicleClearance < VERTICAL_CLEARANCE) break;
      for (const [x, y] of truePoses(t, 20, wallModel, paper || input.routeRevision ? undefined : input.trajectory)) {
        if (x > wallModel.L) continue; // Poses continue beyond the finite walls.
        for (const wall of activeWalls) minVehicleClearance = Math.min(minVehicleClearance,
          wall === 0 ? y - evaluateWall(wallModel, x, wall).value : evaluateWall(wallModel, x, wall).value - y);
      }
    }
    if (recover && !paper && wallSide !== 'both' && minVehicleClearance < VERTICAL_CLEARANCE) {
      // Translate the curved fleet route away from its single wall, preserving its lateral motion.
      const distance = VERTICAL_CLEARANCE - minVehicleClearance + 1e-9;
      wallModel.routeOffset = wallSide === 'upper' ? -distance : distance;
      minVehicleClearance += distance;
    }
    if (minVehicleClearance < VERTICAL_CLEARANCE) reasons.push('vehicle-clearance');
    if (reasons.length) { rejections.push({ attempt, reasons }); continue; }
    const spans = twoLayerWallSpans(wallModel);
    // Keep the calibrated wall acceptance sequence, then place the straight tracks below that wall.
    if (paper && fastDrive) wallModel.driveToWallEnd=true;
    const varied = seededRoutes.has(input.trajectory) ? physicalRoute(wallModel,input.trajectory) : null;
    if (varied) wallModel.starts = varied.posesAt(0,10);
    else if (paper) wallModel.starts = Array.from({length:20}, (_, i) => {
      const rng = createRng(input.seed, 'paper-initial', i + 1);
      const z=rng.normal();
      // A bounded start distribution keeps the full surveyed formation by the entrance.
      const x=wallModel.driveFromEntrance ? 2.95+2.8*Math.tanh(z) : 1+10*z;
      return [x, Math.min(1 + 10 * rng.normal(), bounds.ymin - 3)];
    });
    if(paper && !varied && input.driveFromEntrance){
      // Distinct entrances on a narrow x interval can share the capped ceiling.
      // Fit each new surveyed start below earlier cars, keeping all fleet prefixes.
      for(let i=1;i<wallModel.starts.length;i++){
        const p=wallModel.starts[i];
        for(const [px,py] of wallModel.starts.slice(0,i).sort((a,b)=>b[1]-a[1])){
          const dx=p[0]-px;
          if(Math.hypot(dx,p[1]-py)<1.2)p[1]=py-Math.sqrt(1.2**2-dx**2)-1e-6;
        }
      }
    }
    if (paper && fastDrive && !varied && !input.driveFromEntrance) {
      // Recover only the distance missing at snapshot 100. A 1 m soft margin
      // preserves the order of straight-lane cars instead of pinning all late starts to x=95.
      wallModel.finishAdvanceM=wallModel.starts.map(([x],v)=>{
        const nominalX=x+99+(input.trajectory==='slam-curved' ? maneuver(100,v)[0] : 0);
        const gap=Math.max(0,95-nominalX);
        return gap*gap/(gap+1);
      });
    }
    // Select straight lanes only after accepting the same wall as the curved experiment.
    const straight = input.route === 'straight' && (!input.trajectory || ['slam-forward-straight','slam-layered-straight'].includes(input.trajectory));
    if (straight && !independentFleet) wallModel.straightLaneTop = bounds.ymin - VERTICAL_CLEARANCE;
    // Select the same underlying wall for each upper-wall route before drawing
    // its fleet. Newly drawn paths have a separate RNG and a clearance constraint.
    let minRouteY=Infinity,maxRouteY=-Infinity;
    // A larger cached fleet can serve a smaller one; keep each fleet prefix's display extent.
    const routeFloors=wallSide==='upper' && usesCloseFleet(input.fleetMotionRevision)
      ? Array(20).fill(bounds.ymin) : null;
    const routeCeilings=routeFloors && input.drivePastEnds ? Array(20).fill(bounds.ymax) : null;
    if(input.drivePastEnds)wallModel.drivePastEnds=true;
    if(input.fleetMotionRevision)wallModel.fleetMotionRevision=input.fleetMotionRevision;
    if(input.routeRevision || input.fleetMotionRevision){
      if(input.routeRevision)wallModel.routeRevision=input.routeRevision;
      if(input.freeRouteRevision)wallModel.freeRouteRevision=input.freeRouteRevision;
      if(input.route==='random' || input.route==='free' || independentFleet && straight)wallModel.route=input.route;
      if(independentFleet && input.speedProfile==='variable')wallModel.speedProfile='variable';
      minVehicleClearance=Infinity;
      for(let t=1;t<=120;t++)for(const [v,[x,y]] of truePoses(t,20,wallModel,input.trajectory).entries()){
        if(x>=0 && x<=wallModel.L){
          if(wallSide!=='lower')minVehicleClearance=Math.min(minVehicleClearance,evaluateWall(wallModel,x,1).value-y);
          if(wallSide!=='upper')minVehicleClearance=Math.min(minVehicleClearance,y-evaluateWall(wallModel,x,0).value);
        }
        minRouteY=Math.min(minRouteY,y);maxRouteY=Math.max(maxRouteY,y);
        if(routeFloors)routeFloors[v]=Math.min(routeFloors[v],y);
        if(routeCeilings)routeCeilings[v]=Math.max(routeCeilings[v],y);
      }
    }
    const starts = wallModel.starts, offset = wallModel.routeOffset ?? 0;
    let fleetFloor=bounds.ymin,fleetCeiling=bounds.ymax;
    const fleetCameraBounds=routeFloors?.map((y,i)=>{
      fleetFloor=Math.min(fleetFloor,y);
      if(routeCeilings)fleetCeiling=Math.max(fleetCeiling,routeCeilings[i]);
      return [0,wallModel.L,fleetFloor,fleetCeiling];
    });
    return { spans, walls: sampleWalls(spans, 0.1), wallModel, domain: [...domain],
      // Static display envelope: existing wall + all centreline offsets, never future measurements.
      ...(fleetCameraBounds ? {fleetCameraBounds,cameraBounds:fleetCameraBounds[input.vehicles-1]}
        : [UPPER_FORWARD_ROUTE,GENERAL_FORWARD_ROUTE].includes(input.trajectory) ? {cameraBounds:[0,domain[1]+(fastDrive&&!input.driveFromEntrance?6:0),Math.min(-20,bounds.ymin-28),bounds.ymax]}
        : varied ? {cameraBounds:[0,domain[1],Math.min(-27,bounds.ymin-2),bounds.ymax]}
        : paper ? { cameraBounds: [0, domain[1], Math.min(bounds.ymin, ...starts.map(p=>p[1])) - (input.trajectory ? 1.9 : 0), bounds.ymax] }
        : input.routeRevision ? {cameraBounds:[0,wallModel.L,Math.min(domain[2],bounds.ymin-20,minRouteY-1),bounds.ymax]}
        : input.fleetMotionRevision && wallSide!=='both' ? {cameraBounds:[0,wallModel.L,Math.min(bounds.ymin,minRouteY-1),Math.max(bounds.ymax,maxRouteY+1)]}
        : straight ? { cameraBounds: [0, wallModel.L, wallModel.straightLaneTop - 2 * LATERAL_AMPLITUDE, bounds.ymax] }
        : wallSide === 'both' ? {} : { cameraBounds: [0, wallModel.L,
        Math.min(bounds.ymin, bounds.centreRange[0] + offset - 2), Math.max(bounds.ymax, bounds.centreRange[1] + offset + 2)] }),
      wallGeneration: { attempt, attempts: attempt + 1, rejections, bounds, minVehicleClearance,
        ...(paper ? {trajectory:input.driveFromEntrance ? 'entrance to exit, positive x' : fastDrive ? 'straight +x, nominal 1 m per snapshot with late-start compensation' : 'straight +x, 1 m per snapshot',
          minVehicleClearance: bounds.ymin - Math.max(...starts.map(p=>p[1])) - (input.trajectory ? 1.9 : 0)} : {}),
        ...(['free','random'].includes(input.route)?{trajectory:input.route}:{}),
        ...(straight ? {trajectory:'straight',minVehicleClearance:independentFleet?minVehicleClearance:VERTICAL_CLEARANCE} : {}),
        ...(input.trajectory ? {trajectory:input.trajectory} : {}),
        wallSide, activeWalls, minWidthRequired: wallSide === 'both' ? MIN_VERTICAL_GAP : null,
        vehicleClearanceRequired: varied ? 2 : VERTICAL_CLEARANCE, clearanceAxis: 'y',
        ...(varied ? {minVehicleClearance:varied.minVehicleClearance} : {}),
        validationFleet: { vehicles: varied ? 10 : 20, snapshots: varied ? 100 : 120, wallInterval: [0, wallModel.L] } } };
  }
  throw new Error('Could not fit a wall and vehicle route within the scene limits for this seed.');
}
// Smooth per-vehicle maneuvers start at zero offset. Longitudinal speed stays
// positive; lateral travel on the paper route is bounded by 1.9 m, leaving at
// least 1.1 m below the wall. Periods are in snapshots, offsets are in metres.
function maneuver(t, v) {
  const u = t - 1, phase = (v + 1) * Math.PI * (3 - Math.sqrt(5));
  const x = 2.4 * (Math.sin(phase + 2*Math.PI*u/(35 + v%7)) - Math.sin(phase));
  const s = Math.sin(2*phase);
  const y = 1.9 * (Math.sin(2*phase + 2*Math.PI*u/(23 + v%11)) - s)/(1 + Math.abs(s));
  return [x, y];
}
// Survey bearing (radians CCW from +x) of the physical tangent at t=1.
export function nativeInitialV1Heading(wallModel, x, trajectory = 'slam-curved') {
  if (seededRoutes.has(trajectory)) return physicalRoute(wallModel,trajectory).headingRad;
  if(wallModel?.driveFromEntrance || trajectory==='slam-layered-forward' || trajectory==='slam-layered-straight'){
    const a=truePoses(1,1,wallModel,trajectory)[0],b=truePoses(1.000001,1,wallModel,trajectory)[0];
    return Math.atan2(b[1]-a[1],b[0]-a[0]);
  }
  const phase = Math.PI * (3 - Math.sqrt(5));
  const maneuverDx = 2.4 * (2 * Math.PI / 35) * Math.cos(phase);
  if (wallModel?.starts) {
    const dy = 1.9 * (2 * Math.PI / 23) * Math.cos(2 * phase) / (1 + Math.abs(Math.sin(2 * phase)));
    return Math.atan2(dy, 1 + maneuverDx);
  }
  if (wallModel?.straightLaneTop != null) return 0;
  const dx = (wallModel ? 2 / 3 : .75) + maneuverDx;
  const slope = wallModel ? evaluateCentre(wallModel, Math.min(x, wallModel.L)).first : 0;
  return Math.atan2(dx * (slope + LATERAL_AMPLITUDE * (2 * Math.PI / 30) * Math.cos(2 * Math.PI * x / 30 + 1)), dx);
}
export function truePoses(t, vehicles = 3, wallModel = null, trajectory) {
  if(wallModel?.route==='free')return freePoses(wallModel,t,vehicles);
  if(['slam-layered-forward','slam-layered-straight','slam-layered-random'].includes(trajectory))
    return Array.from({length:vehicles},(_,v)=>layeredForwardPose(wallModel,t,v,trajectory==='slam-layered-random'?'random':trajectory==='slam-layered-straight'));
  if (seededRoutes.has(trajectory)) return physicalRoute(wallModel,trajectory).posesAt(t-1,vehicles);
  if (wallModel?.starts) {
    if(wallModel.driveFromEntrance){
      // At snapshot 100 all tracks are within 6.9 m of the exit. Later prefixes
      // continue smoothly inside the finite wall; t is one-based and may be fractional.
      const elapsed=t-1, progress=(Math.min(99,elapsed)+Math.max(0,elapsed-99)/(1+4*Math.max(0,elapsed-99)))/99;
      return wallModel.starts.slice(0,vehicles).map(([x,y],v)=>{
        const dy=trajectory==='slam-curved'?maneuver(t,v)[1]:0;
        return [x+93.1*progress,y+dy];
      });
    }
    const progress=wallModel.finishAdvanceM ? wallEndProgress(t-1) : 0;
    return wallModel.starts.slice(0,vehicles).map(([x,y],v)=>{
      const advance=(wallModel.finishAdvanceM?.[v]??0)*progress;
      const [dx,dy]=trajectory==='slam-curved' ? maneuver(t,v) : [0,0];
      return [x+t-1+dx+advance,y+dy];
    });
  }
  if(wallModel?.driveFromEntrance && wallModel.driveToWallEnd)
    return Array.from({length:vehicles},(_,v)=>layeredForwardPose(wallModel,t,v,wallModel.route==='random'?'random':wallModel.route==='straight' || wallModel.straightLaneTop!=null));
  // Traverse the identical spatial route 1.4× faster, anchored at the first snapshot.
  const routeTime=wallModel?.driveToWallEnd ? 1+(t-1)*1.4 : t;
  return Array.from({ length: vehicles }, (_, v) => {
    // Fixed initial slots and RNG addresses keep fleet prefixes equal.
    // Archived layered runs advance 2/3 m per snapshot.
    // Legacy reference/random routes retain 0.75 m per snapshot for fixture parity.
    // Neither route depends on requested duration or clamps the final position.
    // Only the centreline is tangent-continued beyond the finite open exit.
    const x0 = v < 3 ? 4 + 3 * v : 1 + 13 * (v - 3) / 16;
    const stepM = wallModel ? 2 / 3 : 0.75;
    const x = x0 + stepM * routeTime + (trajectory === 'slam-curved' && wallModel?.straightLaneTop == null ? maneuver(routeTime,v)[0] : 0);
    if (wallModel?.straightLaneTop != null) {
      // Keep the first three vehicles noncollinear throughout the run; later IDs fill the same 4 m band.
      const laneFraction = v < 3 ? [0, 1, .5][v] : (v - 2) / 19;
      return [x, wallModel.straightLaneTop - 2 * LATERAL_AMPLITUDE * laneFraction];
    }
    const wallX = Math.min(x, wallModel?.L ?? 60),
      centre = wallModel ? evaluateCentre(wallModel, wallX) : { value: 15, first: 0 };
    // The route follows the finished walls' midpoint. The full lateral motion
    // is retained; wall separation supplies clearance instead of shrinking it.
    return [x, centre.value + centre.first * Math.max(0, x - (wallModel?.L ?? 60)) + LATERAL_AMPLITUDE * Math.sin(2 * Math.PI * x / 30 + v + 1) + (wallModel?.routeOffset ?? 0)];
  });
}
/** Noise-free physical snapshot, before optional specular removal/range merging.
 * Input: simulator settings, accepted spans/model and a 1-based t <= snapshots.
 * Output: {t,p[V][2],configs[C]}, C=V(V-1)/2. Each config retains both physical
 * point kinds, true path lengths and sampling diagnostics, but no noise z.
 * Roughness/intensity/cell spacing affect physical diffuse samples; position
 * noise, range noise, specular selection and resolution do not. A reusable
 * cache must match all physical settings and the generator revision separately.
 * Work O(C*(wall cells + sampled points*visibility cost)); memory O(V+points).
 */
export function generateTruthSnapshot(raw, spans, t, wallModel = null) {
  const input = normalizeInput(raw);
  if ((input.scene === 'layered' || input.scene === PAPER_SETTINGS.scene) && !wallModel) throw new Error('Layered snapshots require their accepted truth wall model');
  if (!Number.isInteger(t) || t < 1 || t > input.snapshots) throw new RangeError('Truth snapshot is outside the requested time prefix');
  const p = truePoses(t, input.vehicles, wallModel, input.trajectory),
    activeWalls = [...new Set(spans.map(span => span.wall))];
  const truth = { t, p, configs: [] };
  if (input.route!=='free' && t===1 && input.trajectory && (input.requireInitialV1Heading || needsHeading(raw))) {
    truth.v1InitialHeadingRad=nativeInitialV1Heading(wallModel,p[0][0],input.trajectory);
  }
  for (let i = 0; i < p.length; i++) for (let j = i + 1; j < p.length; j++) {
    const spec = specularPoints(spans, p[i], p[j]);
    const profile = diffuseProfile(spans, p[i], p[j], input.roughness * Math.PI / 180, input.lambda0, input.cellStep);
    // Keep logical lower/upper indices even if one physical wall is absent.
    const diffuse = [], diffuseSampling = { beforeThinning: [0, 0], afterThinning: [0, 0] };
    for (const wall of activeWalls) {
      const cells = profile.cells.filter(c => c.wall === wall);
      const wallProfile = { cells, lambdaTotal: profile.lambdaTotal };
      const diagnostics = {}, points = sampleDiffuse(spans, p[i], p[j], wallProfile, createRng(input.seed, 'diffuse', t, i + 1, j + 1, wall), diagnostics);
      diffuseSampling.beforeThinning[wall] = diagnostics.generated;
      diffuseSampling.afterThinning[wall] = points.length;
      diffuse.push(...points);
    }
    truth.configs.push({ i: i + 1, j: j + 1,
      specular: spec.slice(), diffuse,
      lambdaTotal: profile.lambdaTotal, diffuseSampling,
      generated: { specular: spec.length, diffuse: diffuse.length },
      numericalDiagnostics: spec.diagnostics ?? { degenerateSpans: [], unresolved: 0 },
    });
  }
  return truth;
}

/** Apply current noise and observation settings to a physical snapshot.
 * Input: raw truth for Vmax vehicles and matching physical settings/seed.
 * Timed APs and drive sensors also use the preceding positions [V,2] in m.
 * A drive stream keeps its own truth-side headings [V] after the first move.
 * Limited APs use S physical wall spans for visibility in O(V S) extra time.
 * Output: legacy {truth,wire} for V<=Vmax, with new owned arrays. Only wire's
 * measured positions/covariances/ranges may cross into an online estimator.
 * Pair filtering uses vehicle IDs, not a prefix of the Vmax pair array.
 * Preserve RNG order: assign every point's z before merging, then shuffle the
 * retained paths. Position covariance is sigmaP^2 I and dHat=rho+sigmaD*z.
 * Work O(Vmax^2+points), or O(points log points) when resolution merging sorts;
 * memory O(V+selected points). No field, estimator or evaluation result is reused.
 */
export function measureTruthSnapshot(raw, snapshot, previousPoses, spans, driveHeadings) {
  const input = normalizeInput(raw), t = snapshot?.t, positions = snapshot?.p;
  if (!Number.isInteger(t) || t < 1 || t > input.snapshots) throw new RangeError('Truth snapshot is outside the requested time prefix');
  if (!Array.isArray(positions) || positions.length < input.vehicles || positions.length > 20
    || !positions.every(p => Array.isArray(p) && p.length === 2 && p.every(Number.isFinite)))
    throw new RangeError('Truth snapshot does not contain the requested vehicle prefix');
  const maximum = positions.length, configs = snapshot.configs;
  if (!Array.isArray(configs) || configs.length !== maximum * (maximum - 1) / 2)
    throw new RangeError('Truth snapshot must contain every vehicle pair');
  let index = 0;
  for (let i = 1; i <= maximum; i++) for (let j = i + 1; j <= maximum; j++) {
    const config = configs[index++];
    if (config?.i !== i || config?.j !== j || !Array.isArray(config.specular) || !Array.isArray(config.diffuse))
      throw new RangeError('Truth snapshot pairs must follow canonical vehicle ID order');
  }
  const p = positions.slice(0, input.vehicles).map(q => q.slice()), sigma2 = input.sigmaP ** 2,
    poseNoise = p.map((_, v) => {
      const rng = createRng(input.seed, 'pose', t, v + 1);
      return [rng.normal(), rng.normal()];
    }), pHat = p.map((q, v) => q.map((a, k) => a + input.sigmaP * poseNoise[v][k])),
    truth = { t, p, poseNoise, configs: [] }, measured = { t, configs: [] };
  for (const config of configs) {
    const { i, j } = config;
    if (i > input.vehicles || j > input.vehicles) continue;
    const spec = input.specular ? config.specular : [], diffuse = config.diffuse,
      specRng = createRng(input.seed, 'specNoise', t, i, j), diffRng = createRng(input.seed, 'diffNoise', t, i, j);
    const tagged = [
      ...spec.map(point => ({ ...point, s: point.s.slice(), kind: 'specular', z: specRng.normal() })),
      ...diffuse.map(point => ({ ...point, s: point.s.slice(), kind: 'diffuse', z: diffRng.normal() })),
    ];
    let emitted = tagged;
    if (input.resolution > 0) {
      emitted = []; let previous = -Infinity;
      for (const point of tagged.slice().sort((a, b) => a.rho - b.rho))
        if (point.rho - previous >= input.resolution) { emitted.push(point); previous = point.rho; }
    }
    const paths = emitted.map(point => ({ dHat: point.rho + input.sigmaD * point.z, sigmaD: input.sigmaD }));
    const shuffle = createRng(input.seed, 'shuffle', t, i, j);
    for (let k = paths.length - 1; k > 0; k--) {
      const n = Math.floor(shuffle.uniform() * (k + 1)); [paths[k], paths[n]] = [paths[n], paths[k]];
    }
    truth.configs.push({ i, j,
      specular: emitted.filter(q => q.kind === 'specular').map(({ kind, ...q }) => q),
      diffuse: emitted.filter(q => q.kind === 'diffuse').map(({ kind, ...q }) => q),
      lambdaTotal: config.lambdaTotal.slice(),
      diffuseSampling: { beforeThinning: config.diffuseSampling.beforeThinning.slice(), afterThinning: config.diffuseSampling.afterThinning.slice() },
      // Existing generated counts are visible paths before resolution merging.
      generated: { specular: spec.length, diffuse: diffuse.length },
      numericalDiagnostics: input.specular ? structuredClone(config.numericalDiagnostics) : { degenerateSpans: [], unresolved: 0 },
    });
    measured.configs.push({ i, j, pHat_i: pHat[i - 1], pHat_j: pHat[j - 1],
      Sigma_i: [sigma2, 0, sigma2], Sigma_j: [sigma2, 0, sigma2], paths });
  }
  const sensors=measurementInput(input,raw);
  const heading=t===1 && sensors.slamInitialHeading ? snapshot.v1InitialHeadingRad : undefined;
  return { truth, wire: measureSlamWire(makeWire(measured), p, sensors, sensors.rightMethod, heading, previousPoses, spans, driveHeadings) };
}
/** Uncached composition preserves the existing truth/wire contract. */
export function generateSnapshot(input, spans, t, wallModel = null, previous, driveHeadings) {
  const snapshot=generateTruthSnapshot(input,spans,t,wallModel);
  if(t>1 && !driveHeadings && (usesDrive(input.leftMethod)||usesDrive(input.rightMethod))){
    // Random access reconstructs sensor state from the past only, O(t V).
    // Streaming callers retain their headings so each update stays O(V).
    driveHeadings=[];
    const {trajectory,seed}=normalizeInput(input);
    for(let k=1;k<t;k++){
      const poses=truePoses(k,snapshot.p.length,wallModel,trajectory);
      if(k>1)measureDrive(poses,previous,driveHeadings,seed,k);
      previous=poses;
    }
  }
  if(!previous && input.apMode==='timed24' && t>1)previous=truePoses(t-1,snapshot.p.length,wallModel,input.trajectory);
  return measureTruthSnapshot(input,snapshot,previous,spans,driveHeadings);
}
export async function generateScenario(raw, progress = () => {}) {
  const started = performance.now(), input = normalizeInput(raw), geometry = createSceneGeometry(input);
  const measuredInput = measurementInput(input,raw);
  const truth = [], wire = [], driveHeadings=[];
  for (let t = 1; t <= input.snapshots; t++) {
    const result = generateSnapshot(measuredInput, geometry.spans, t, geometry.wallModel,truth.at(-1)?.p,driveHeadings);
    truth.push(result.truth); wire.push(result.wire); progress(t, input.snapshots);
    // Yield only on the truth side; the estimator still receives one causal snapshot at a time.
    await new Promise(resolve => setTimeout(resolve, 0));
  }
  return { input, ...geometry, truth, wire, simulatorMs: performance.now() - started };
}
