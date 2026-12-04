import {linear,swish,mean} from './causal-refinement.mjs';

function softmax(x){
 const top=Math.max(...x),v=x.map(q=>Math.exp(q-top)),sum=v.reduce((a,b)=>a+b,0);
 return v.map(q=>q/sum);
}
function softplus(x){return Math.max(x,0)+Math.log1p(Math.exp(-Math.abs(x)));}

// At each of 25 x coordinates, estimate two boundary-height distributions
// from the shared causal vehicle states. No absolute vehicle coordinate
// enters the learned head. Its output is registered by the inferred centroid.
export function contextPosterior(weights,poses,h) {
 const center=mean(poses),geometry=poses.map(p=>[(p[0]-center[0])/18,(p[1]-center[1])/10]);
 const fleet=mean(h),prob=[];
 for(let j=0;j<25;j++){
  const x=(-18+j*1.5)/18,dist=geometry.map(q=>x-q[0]);
  const mix=softmax(dist.map(d=>-3*Math.abs(d)));
  const blocks=h.map((v,i)=>linear(weights,'node.2',
    linear(weights,'node.0',[...v,...geometry[i],dist[i],dist[i]**2],swish),swish));
  const avg=blocks[0].map((_,k)=>blocks.reduce((a,q,i)=>a+q[k]*mix[i],0));
  const mx=blocks[0].map((_,k)=>Math.max(...blocks.map(a=>a[k])));
  const z=linear(weights,'read.4',linear(weights,'read.2',linear(weights,'read.0',[...avg,...mx,...fleet,x],swish),swish));
  prob.push([0,1].map(side=>{
   const a=z.slice(7*side,7*side+7),mu=a.slice(0,2).map(v=>v*12),sd=a.slice(2,4).map(v=>.30+2*softplus(v));
   const pi=softmax(a.slice(4,6)),pr=1/(1+Math.exp(-a[6]));
   const raw=Array.from({length:129},(_,l)=>{
    const y=-48+.75*l;
    const t=mu.map((m,k)=>-.5*((y-m)/sd[k])**2+Math.log(pi[k]/sd[k]));
    const v=Math.max(...t);return v+Math.log(Math.exp(t[0]-v)+Math.exp(t[1]-v));
   });
   return [...softmax(raw).map(v=>pr*v),1-pr];
  }));
 }
 return {center,prob};
}
