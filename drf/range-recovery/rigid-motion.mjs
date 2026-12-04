import {mean,linear,swish} from './causal-refinement.mjs';

const previous=(history,lag,current)=>history.length?history[Math.max(0,history.length-lag)]:current;
function retain(history,item,limit){history.push(item);if(history.length>limit)history.shift();}

// Estimate a causal rigid correction of the Direct fleet. Rotation about the
// inferred centroid and a common translation preserve inter-vehicle distances.
// The first translation fixes V1 exactly. Inputs are current estimates [V,2]
// and receiver graph states [V,48]. Temporal caches are bounded at 32 frames.
export class RigidMotion {
 constructor(w){this.w=w;this.centres=[];this.referenceOffsets=[];this.history=[[],[],[]];}
 step(poses,h){
  const center=mean(poses),q=poses.map(p=>p.map((v,k)=>v-center[k]));
  const large=h[0].map((_,k)=>Math.max(...h.map(v=>v[k])));
  const sd=center.map((_,k)=>Math.sqrt(q.reduce((s,v)=>s+v[k]*v[k],0)/q.length));
  if(!this.center0)this.center0=center;
  const x=[...mean(h),...large,...h[0],...q[0].map(v=>v/12),...sd.map(v=>v/12),...center.map((v,k)=>(v-this.center0[k])/32)];
  for(const lag of [1,4,12]){
   const c=previous(this.centres,lag,center),v=previous(this.referenceOffsets,lag,q[0]);
   x.push(...center.map((u,k)=>(u-c[k])/lag),...q[0].map((u,k)=>(u-v[k])/lag));
  }
  retain(this.centres,center,12);retain(this.referenceOffsets,q[0],12);
  let state=linear(this.w,'embed',x,Math.tanh);
  for(const [k,lag] of [1,5,16].entries()){
   const buf=this.history[k],a=previous(buf,lag,state),b=previous(buf,2*lag,state),old=state;
   state=linear(this.w,'mix.'+k,[...state,...a,...b],Math.tanh).map((v,j)=>old[j]+.5*v);
   retain(buf,old,2*lag);
  }
  this.firstState??=state;
  const z=linear(this.w,'out.2',linear(this.w,'out.0',[...state,...this.firstState],swish),Math.tanh);
  const angle=.60*z[0],cs=Math.cos(angle),sn=Math.sin(angle),bias=[7*z[1],6*z[2]];
  const rot=q.map(([x,y])=>[x*cs-y*sn,x*sn+y*cs]);
  if(!this.initialBias){
   this.initialBias=bias;this.initialDelta=rot[0].map((v,k)=>center[k]+v-poses[0][k]);
  }
  return rot.map(p=>p.map((v,k)=>center[k]+v-this.initialDelta[k]+bias[k]-this.initialBias[k]));
 }
}
