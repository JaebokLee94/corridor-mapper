import {createRangeRateEstimator} from './range-recovery/initial-heading-motion.mjs';
import {ForwardRangeMotion} from './range-recovery/forward-motion.mjs';
import {remapPrefix} from './range-recovery/remap.mjs?v=20261208-upper-map-speed';
import {PrefixWallMap} from './slam-prefix-map.mjs';
import {EchoOnlySlam,readEchoLinks} from './slam-echo-only.mjs?v=20261208-upper-map-speed';
import {RangeOnlySlam} from './slam-range-only.mjs?v=20261208-upper-map-speed';
import {DirectPosePredictor} from './direct-pose-model.mjs?v=20261204-echo-only-joint';
import {receiverWire} from './slam-measurements.mjs?v=20261214-ap-visibility';
import {SoftRangeBundle} from './soft-range-bundle.mjs';
import {PairedAssociationMap} from './paired-association-map.mjs';

const point = p => Array.isArray(p) && p.length===2 && Number.isFinite(p[0]) && Number.isFinite(p[1]);
const copy = points => points.map(p=>p.slice());
const heads = ['base','soft','em','soft-em'];

function validateDirectRanges(ranges,vehicles) {
  const pairs = new Set();
  for (const {i,j,dHat,sigmaD} of ranges) {
    const a=Math.min(i,j), b=Math.max(i,j), key=a*vehicles+b;
    if (!Number.isInteger(i)||!Number.isInteger(j)||a<1||a>=b||b>vehicles||pairs.has(key)||
        !Number.isFinite(dHat)||(sigmaD!==undefined&&(!Number.isFinite(sigmaD)||sigmaD<0))) {
      throw new RangeError('Invalid or repeated direct vehicle range');
    }
    pairs.add(key);
  }
}

function connectedPositiveRanges(ranges,vehicles) {
  const parent=Array.from({length:vehicles},(_,i)=>i);
  function root(i) {while (parent[i]!==i) i=parent[i];return i;}
  for (const {i,j,dHat} of ranges) if (dHat>0) parent[root(i-1)]=root(j-1);
  const first=root(0);
  return parent.every((_,i)=>root(i)===first);
}

/** Online sensor packets -> surveyed-world poses[V,2] and wall polylines (m).
 * The injected estimator receives the projected, ordered receiver stream only.
 * EchoSpline's existing knot, support, map schedule and stationary kernel options
 * go to the actual mapping engine. A soft head additionally fits the last ten
 * snapshots. The two-wall readout uses up to 24 older sampled frames plus ends.
 */
export class JointRangeRecovery {
  constructor({vehicles,direct=false,sigmaD=.4,finalT,mapStride=8,poseSteps=2,spacing=2,
               mapHead='base',poseEstimator,profileFactory,reportRefinement,prefixWindow=0,slamInitialHeading=false,forwardOnly=false,forwardCoefficients,exitFrame,...options}={}) {
    if (!poseEstimator || typeof poseEstimator.step!=='function') throw new TypeError('A causal pose estimator is required');
    if (!heads.includes(mapHead)) throw new RangeError('Unknown joint SLAM map head');
    this.n=vehicles;
    this.useDirectRanges=direct;
    this.forward=forwardOnly?new ForwardRangeMotion({direct,coefficients:forwardCoefficients,exitFrame}):null;
    this.slamInitialHeading=direct && slamInitialHeading && !forwardOnly;
    this.method=direct?'spline-slam-range':'spline-slam';
    this.settings={...options,vehicles,sigmaD,finalT,mapStride,poseSteps,spacing,mapMode:options.mapMode??'local'};
    this.mapHead=mapHead;
    this.reportRefinement=reportRefinement;
    this.poseEstimator=poseEstimator;
    this.profileFactory=direct&&!forwardOnly?profileFactory:undefined;
    this.mapRecords=direct&&!forwardOnly&&poseEstimator.mapPositions?[]:null;
    this.base=new EchoOnlySlam({...this.settings,posePredictor:undefined,...(this.forward?{poseSteps:0}:{})});
    this.bundle=!forwardOnly&&poseSteps>0&&(mapHead==='soft'||mapHead==='soft-em')?new SoftRangeBundle({...this.settings,direct}):null;
    this.paired=!forwardOnly&&(mapHead==='em'||mapHead==='soft-em')?new PairedAssociationMap({step:spacing}):null;
    this.prefixMap=!forwardOnly&&!direct&&prefixWindow?new PrefixWallMap(prefixWindow,replayPose=>
      new JointRangeRecovery({...this.settings,mapHead,poseEstimator:replayPose})):null;
    this.t=0;
    this.curves=[];
  }

  stepForward(wire,proposal,observations,relative={}) {
    const poses=this.forward.step(proposal,wire);
    this.t=wire.t;
    if(poses.length!==this.n){
      return {...relative,estimatedPoses:poses,curves:[],poseEvidence:{...relative.poseEvidence,forwardOnly:true,priorOnly:wire.t>1}};
    }
    const packet={t:wire.t,configs:wire.configs,...(wire.t===1?{slamKnownStarts:poses}:{})};
    const {knownStartsWorld,...map}=this.base.step(packet,()=>poses);
    this.poses=poses;
    return {...map,estimatedPoses:copy(poses),anchorWorld:this.anchor.slice(),posePopulation:'all',
      ...(this.useDirectRanges?{ambiguous:true}:{knownStartsWorld}),
      poseEvidence:{...map.poseEvidence,...relative.poseEvidence,forwardOnly:true,observedVehicles:observations,
        priorOnly:wire.t>1&&observations===0,...(this.useDirectRanges?{directRangeCount:wire.slamDirectRanges.length,unresolvedOrientation:true}:{})}};
  }

  step(input) {
    if (input.t!==this.t+1) throw new RangeError('Expected consecutive receiver packets');
    if (input.t>1 && (this.useDirectRanges?input.slamAnchorStart:input.slamKnownStarts)!==undefined) {
      throw new RangeError('Initial survey accepted only at snapshot 1');
    }
    const wire=receiverWire(input,this.method,this);
    const links=readEchoLinks(wire.configs,this.n);
    const ranges=wire.slamDirectRanges??[];
    if (this.useDirectRanges) validateDirectRanges(ranges,this.n);
    // An acquisition may report either order for a pair. The learned edge
    // tables and soft assignment use one stable representation of the contract.
    for (const row of [...wire.configs,...ranges]) if (row.i>row.j) [row.i,row.j]=[row.j,row.i];
    const pairOrder=(a,b)=>a.i-b.i||a.j-b.j;
    wire.configs.sort(pairOrder);
    ranges.sort(pairOrder);
    for (const row of wire.configs) row.paths.sort((a,b)=>a.dHat-b.dHat);
    if (wire.t===1) {
      if (this.useDirectRanges) {
        if (!point(wire.slamAnchorStart)) throw new RangeError('V1 requires a single surveyed anchor at snapshot 1');
        this.anchor=wire.slamAnchorStart.slice();
        if(this.slamInitialHeading) this.startupMotion=createRangeRateEstimator(this.anchor,wire.slamAnchorHeadingRad,this.settings.sigmaD);
        // A Gaussian range error on a very short measured edge can cross zero.
        // Its finite reading still belongs to the complete acquisition graph.
        if (ranges.length!==this.n*(this.n-1)/2 || !connectedPositiveRanges(ranges,this.n)) {
          this.fallback=new RangeOnlySlam({rangeTracking:true,rangePriorSd:3,gaugePrior:'up',
            directPredictor:(n,anchor)=>new DirectPosePredictor(n,anchor),...this.settings});
        }
      } else {
        if (!Array.isArray(wire.slamKnownStarts)||wire.slamKnownStarts.length!==this.n||!Array.from(wire.slamKnownStarts).every(point)) {
          throw new RangeError('All initial surveyed vehicle positions are required');
        }
        this.anchor=wire.slamKnownStarts[0].slice();
      }
    }
    if (this.fallback) {
      // A disconnected positive-distance graph cannot register the fleet at
      // t1. Do not create a zero-length edge to infer its world position.
      const result=this.fallback.step({...wire,slamDirectRanges:ranges.filter(r=>r.dHat>0)});
      this.t=wire.t;
      if(this.slamInitialHeading)result.poseEvidence.initialHeadingUsed=false;
      return this.forward?this.stepForward(wire,result.estimatedPoses,result.poseEvidence.observedVehicles,result):result;
    }
    if (wire.t===1 && this.profileFactory) this.profile=this.profileFactory(this.anchor.slice());
    const heard=new Set();
    for (const {i,j,paths} of links) if (paths.some(p=>p.dHat>0)) {heard.add(i);heard.add(j);}
    const echoObserved=heard.size>0;
    for (const {i,j,dHat} of ranges) if (dHat>0) {heard.add(i-1);heard.add(j-1);}
    const predicted=this.poseEstimator.step(wire);
    if (!Array.isArray(predicted)||predicted.length!==this.n||!Array.from(predicted).every(point)) {
      throw new RangeError('Invalid learned world position proposal');
    }
    const holdWorld=wire.t>1 && heard.size===0;
    const poses=copy(!this.forward&&holdWorld?this.poses:predicted);
    if (wire.t===1) {
      if (this.useDirectRanges) poses[0]=this.anchor.slice();
      else for (let i=0;i<this.n;i++) poses[i]=wire.slamKnownStarts[i].slice();
    }
    if(this.forward)return this.stepForward(wire,poses,heard.size);
    // On Direct t1 these are inferred initial positions for the private map
    // engine. V1 alone is surveyed and reported as such in the public result.
    const packet={t:wire.t,configs:wire.configs,...(wire.t===1?{slamKnownStarts:poses}:{})};
    const base=this.base.step(packet,()=>poses);
    const refinement=this.bundle?.step(wire,poses,base.curves,holdWorld);
    this.poses=copy(refinement?.estimatedPoses??poses);
    const update=(!holdWorld && (!this.profile||echoObserved)) && (refinement?.mapUpdated??base.mapUpdated);
    const curves=refinement?.curves??base.curves;
    this.paired?.observe({t:wire.t,poses:this.poses,
      links:links.map(({i,j,paths})=>({i,j,paths:paths.map(p=>p.dHat)}))});
    // The profile trains and scores on these final inferred positions. Never
    // feed the supplemental curves back into EchoSpline or the pose solve.
    if (this.profile && echoObserved) this.profile.observe(wire.t,this.poses,wire.configs,this.poseEstimator.profileContext);
    this.mapRecords?.push({t:wire.t,links,online:this.poses,scheduled:base.mapUpdated&&wire.t>1});
    if (update) {
      const history=this.mapRecords&&this.poseEstimator.mapPositions();
      let fitted;
      if (history) fitted=remapPrefix(this.base,this.mapRecords,history,!!this.paired);
      else fitted=this.paired?this.paired.curves(curves):curves;
      this.curves=this.profile?this.profile.curves(fitted):fitted;
    } else if (!this.paired && !this.profile && !holdWorld) this.curves=curves;
    this.t=wire.t;
    const {knownStartsWorld,...result}=base;
    const published=this.prefixMap?.step(wire,this.poses,update,this.curves)??this.curves;
    const output={...result,estimatedPoses:copy(this.poses),curves:published,mapUpdated:update,posePopulation:'all',
      ...(this.useDirectRanges?{ambiguous:true}:{knownStartsWorld}),anchorWorld:this.anchor.slice(),
      poseEvidence:{...base.poseEvidence,observedVehicles:heard.size,priorOnly:wire.t>1&&!heard.size,mapHead:this.mapHead,supplementalProfile:!!this.profile,
        ...(this.useDirectRanges?{directRangeCount:ranges.length,echoOnlyPrior:base.poseEvidence.priorOnly,unresolvedOrientation:true,worldFrameRegistered:true,delayedInitialization:false}:{})}};
    if(this.startupMotion){
      // Keep acquisition IDs attached to their slots even when a pair is missing.
      const lengths=new Float64Array(this.n*(this.n-1)/2).fill(NaN);
      for(const {i,j,dHat} of ranges) lengths[(i-1)*(2*this.n-i)/2+j-i-1]=dHat;
      output.estimatedPoses=this.startupMotion.step(output.estimatedPoses,lengths).positions;
      output.poseEvidence.initialHeadingUsed=true;
      output.poseEvidence.mirrorAmbiguous=true;
    }
    if(this.reportRefinement){
      const refined=this.reportRefinement.step(wire,output);
      output.estimatedPoses=copy(refined.estimatedPoses);
      output.curves=refined.curves;
    }
    return output;
  }
}

// Use the same constructor both in EchoComparison and in code/replay.mjs.
// makePose(options) constructs the frozen weights/policy for the selected mode.
export function createRecoveryFactory(makePose,defaults={}) {
  return async ({mode,vehicles,sigmaD,finalT,...settings})=>{
    if (!['spline-slam','spline-slam-range'].includes(mode)) throw new RangeError('Unknown range-only SLAM mode');
    const options={...defaults,...settings,vehicles,sigmaD,finalT,direct:mode==='spline-slam-range'};
    return new JointRangeRecovery({...options,poseEstimator:await makePose(options)});
  };
}
