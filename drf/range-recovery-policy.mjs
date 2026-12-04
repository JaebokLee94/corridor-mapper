import {CurveMapPose} from './range-recovery/sparse-map-path.mjs';
import sparseMapWeights from './range-recovery/sparse-wall-weights.mjs';
import {createDirectSurvey} from './range-recovery/direct-survey.mjs';
import {ProfileMap} from './range-recovery/profile-map.mjs';
import {contextPosterior} from './range-recovery/context-posterior.mjs';
import contextWeights from './range-recovery/context-weights.mjs';
import profileWeights from './range-recovery/profile-weights.mjs';
import {RecoveryPose} from './range-recovery/recovery-pose.mjs';
import {CausalRefinement,mean} from './range-recovery/causal-refinement.mjs';
import {SequenceGate} from './range-recovery/sequence-gate.mjs';
import {HarmonicMotion} from './range-recovery/harmonic-motion.mjs';
import echoHarmonic from './range-recovery/echo-harmonic.mjs';
import directHarmonic from './range-recovery/direct-harmonic.mjs';
import {RigidMotion} from './range-recovery/rigid-motion.mjs';
import directRigid from './range-recovery/direct-rigid.mjs';
import {GaugeCorrection} from './range-recovery/gauge-head.mjs';
import echoBase from './range-recovery/echo-base.mjs';
import echoGeneric from './range-recovery/echo-generic.mjs';
import echoRefine from './range-recovery/echo-refine.mjs';
import echoGate from './range-recovery/echo-gate.mjs';
import directBase from './range-recovery/direct-base.mjs';
import directGeneric from './range-recovery/direct-generic.mjs';
import directRefine from './range-recovery/direct-refine.mjs';
import directGate from './range-recovery/direct-gate.mjs';
import directOrientation from './range-recovery/direct-orientation.mjs';

// Calibration on held-out development trajectories. These are global model
// parameters. The receiver never receives a scenario identifier or route phase.
const echoModel = {base:echoBase, generic:echoGeneric, refine:echoRefine, gate:echoGate,
  harmonic:echoHarmonic, lag:8, fraction:.67, sharpness:3, offset:1.5, translation:[1,1], formation:1};
const directModel = {base:directBase, generic:directGeneric, refine:directRefine, gate:directGate,
  harmonic:directHarmonic, lag:16, fraction:.33, sharpness:1.7, offset:1, translation:[0,1], formation:1};

export function recoveryMapPolicy({direct}) {
  return direct?{mapHead:'em',profileFactory:anchor=>new ProfileMap(profileWeights(),anchor,3,(poses,hidden)=>contextPosterior(contextWeights(),poses,hidden))}:{mapHead:'soft-em',prefixWindow:19};
}

// The training encoder has one row for every unordered pair. A missing echo
// record is an empty path list, and can still carry a measured direct range.
function allPairs(wire,n) {
  if(wire.configs.length===n*(n-1)/2)return wire;
  const existing=new Map(wire.configs.map(row=>[row.i*n+row.j,row]));
  const configs=[];
  for(let i=1;i<=n;i++)for(let j=i+1;j<=n;j++)configs.push(existing.get(i*n+j)??{i,j,paths:[]});
  return {...wire,configs};
}

/** Projected receiver packet at time t -> vehicle positions [V][2] in metres.
 * Initial coordinates register the world frame. A sequence model selects a
 * mixture of two motion estimates using only measured prefixes. The Direct
 * estimator also fits current inter-vehicle distances and both mirror choices.
 * O(V²H² + VtH) work per frame at fixed layer count, O(VtH) attention cache.
 */
export function createRecoveryPose({direct=false,vehicles}) {
  const model=direct?directModel:echoModel;
  // A sparse fleet has fewer independent links. Its calibration gives a
  // sustained change in the observed range sequence more weight.
  const sparse=!direct&&vehicles<=3;
  const lag=sparse?32:model.lag,offset=sparse?4.5:model.offset;
  const refine=new CausalRefinement(model.refine(),direct);
  const gate=new SequenceGate(model.gate(),direct);
  const orientation=direct?new GaugeCorrection(directOrientation(),'soft'):null;
  const oscillator=new HarmonicMotion(model.harmonic());
  const registration=direct?new RigidMotion(directRigid()):null;
  const updateRate=lag===1?1:1-Math.exp(-1/lag);
  let survey,nominal,general,firstGeneral,firstCentre,averageLogOdds;
  const directSurvey=direct?createDirectSurvey():null;
  // Three vehicles have only three independent pair readings per frame. The
  // sparse map head was trained on wall-normal errors for the curved-route
  // model. Elsewhere the metric survey provides the historical registration.
  const sparsePath=direct&&vehicles===3?new CurveMapPose(sparseMapWeights()):null;
  return {...(directSurvey?{mapPositions:()=>sparsePath?.estimate()??directSurvey.mapPositions()}:{}),step(packet){
    const wire=allPairs(packet,vehicles);
    if(wire.t===1) {
      survey=direct?Array.from({length:vehicles},()=>wire.slamAnchorStart.slice()):wire.slamKnownStarts;
      const geometry=direct?{vehicles,anchor:wire.slamAnchorStart}:survey;
      nominal=new RecoveryPose(geometry,{direct,weights:model.base(),conditional:true});
      general=new RecoveryPose(geometry,{direct,weights:model.generic()});
    }
    const links=wire.configs.map(({i,j,paths})=>({i:i-1,j:j-1,paths}));
    const ranges=direct?wire.slamDirectRanges:[];
    let specialist=refine.step(wire,nominal.step(links,ranges));
    if(orientation)specialist=orientation.step(wire,specialist,refine.lastHidden);
    specialist=oscillator.step(wire,specialist,refine.lastHidden);
    if(registration)specialist=registration.step(specialist,refine.lastHidden);
    const broad=general.step(links,ranges);
    const centre=mean(broad);
    if(wire.t===1){firstGeneral=broad;firstCentre=centre;}
    const probability=gate.weight(wire,survey,vehicles);
    const logOdds=Math.log(Math.max(1e-9,probability)/Math.max(1e-9,1-probability));
    averageLogOdds=averageLogOdds===undefined?logOdds:averageLogOdds+updateRate*(logOdds-averageLogOdds);
    const filtered=(1-model.fraction)*logOdds+model.fraction*averageLogOdds;
    const weight=1/(1+Math.exp(-model.sharpness*filtered-offset));
    if(direct)this.profileContext={weight,hidden:refine.lastHidden};
    const fallback=broad.map((p,i)=>p.map((v,k)=>{
      const common=centre[k]-firstCentre[k],relative=v-firstGeneral[i][k]-common;
      return firstGeneral[i][k]+model.translation[k]*common+model.formation*relative;
    }));
    const baseline=fallback.map((p,i)=>p.map((v,k)=>v+weight*(specialist[i][k]-v)));
    if(!directSurvey)return baseline;
    sparsePath?.observe(wire,specialist,refine.lastHidden,baseline,weight);
    return directSurvey.observe(wire,{specialist,hidden:refine.lastHidden,broad:fallback,weight});
  }};
}
