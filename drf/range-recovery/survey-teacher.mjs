// Concrete factory using the same frozen NoDirect nominal TCN, attention,
// and harmonic head as the validated v3 simulator, with inferred t0 starts.
import {RecoveryPose} from './recovery-pose.mjs';
import {CausalRefinement} from './causal-refinement.mjs';
import {HarmonicMotion} from './harmonic-motion.mjs';
import echoBase from './echo-base.mjs';
import echoRefine from './echo-refine.mjs';
import echoHarmonic from './echo-harmonic.mjs';
export function createSurveyTeacher(starts){
 const base=new RecoveryPose(starts,{direct:false,weights:echoBase(),conditional:true});
 const ref=new CausalRefinement(echoRefine(),false),harm=new HarmonicMotion(echoHarmonic());
 return {step(wire){
  const links=wire.configs.map(({i,j,paths})=>({i:i-1,j:j-1,paths}));
  const p=ref.step(wire,base.step(links,[]));return harm.step(wire,p,ref.lastHidden);
 }};
}
