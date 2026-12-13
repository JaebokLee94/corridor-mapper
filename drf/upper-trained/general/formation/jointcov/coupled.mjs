import {frame,solve} from '../profile.mjs';
import {system} from './inputs.mjs';
import {edgesOf} from '../omit.mjs';
import {applyFusion} from '../transport.mjs';

const M=66,W=51,zeros=n=>new Float64Array(n);
const dot=(a,b)=>{let z=0;for(let i=0;i<b.length;i++)z+=a[i]*b[i];return z;};
function branch(model,stats,x){
  const layer=(k,v)=>model[k+'.weight'].map((a,j)=>dot(a,v)+model[k+'.bias'][j]);
  let a=x.map(row=>layer('first',row.map((u,i)=>Math.max(-5,Math.min(5,(u-stats.mean[i])/stats.std[i])))).map(u=>Math.max(0,u)));
  const pad=zeros(24);
  for(const d of [0,1,2]){
    const k=2**d;
    a=a.map((h,i)=>layer('blocks.'+d,[...a[i-k]??pad,...h,...a[i+k]??pad]).map((v,j)=>h[j]+.5*Math.max(v,0)));
  }
  return a.map(v=>layer('out',v));
}
// Precision Q may be dense. The lower Cholesky solve computes both halves
// of the correction together. Diagonal variances are extracted from L^-1,
// never by interpolating variance values between knots. All distances in m.
export function mapStep(H,b,Q,gamma,mu,scale,variance){
  const A=zeros(M*M),rhs=zeros(M);
  for(let i=0;i<M;i++){
    rhs[i]=gamma*b[i];
    for(let j=0;j<M;j++){
      const k=M*i+j,a=scale?Q[i][j]/(scale[i]*scale[j]):Q[i][j];
      A[k]=a+gamma*H[k];
      if(mu)rhs[i]+=a*mu[j];
    }
  }
  return solve(A,rhs,M,variance);
}
export function condition(sys,arm,prior,net,diagnose=false){
  const {H,b,w,p}=sys,j=Math.max(0,Math.round(w[0][2]*4)-1);
  const P=prior.pdiag[j],Q=prior.q[j];
  const base=mapStep(H,b,Q,.12,null,null,true);
  const {diag,z}=base;
  const x=w.map((v,i)=>[...v,z[i],diag[i]/P[i]]);
  const y=p.map((v,i)=>[...v,z[i+51],z[i+56],z[i+61],...[51,56,61].map(l=>diag[l+i]/P[l+i])]);
  // Moment matching over the three conditional Gaussian solutions:
  // Var(Z) = mean(Var(Z|model) + E[Z|model]^2) - E[Z]^2.
  const mean=zeros(M),post=zeros(M),n=net.members.length;
  for(const model of net.members){
    const A=branch(model.wall,net.wall,x),B=branch(model.pose,net.pose,y);
    const mu=zeros(M),s=zeros(M);
    for(let i=0;i<M;i++){
      const wall=i<W,k=wall?0:Math.floor((i-W)/5);
      const r=wall?A[i]:B[(i-W)%5];
      mu[i]=(!wall||w[i][4])?2*Math.sqrt(P[i])*Math.tanh(r[k]/2):0;
      s[i]=Math.exp(.9*Math.tanh(r[k+(wall?1:3)]));
    }
    const fit=mapStep(H,b,Q,.12,mu,s,diagnose);
    for(let i=0;i<M;i++){
      mean[i]+=fit.z[i]/n;
      if(diagnose)post[i]+=(fit.diag[i]+fit.z[i]**2)/n;
    }
  }
  if(diagnose)for(let i=0;i<M;i++)post[i]-=mean[i]**2;
  return {z:mean,diag:post};
}
// A common rigid correction preserves pair distances. Project only the
// forward translation to the feasible half-line for all n vehicles at once.
export function move(p,dx,dy,arc,prev){
  const [x,y,r]=frame(p),c=Math.cos(arc/r),s=Math.sin(arc/r);
  const q=p.map(([a,b])=>[x+c*(a-x)-s*(b-y),y+s*(a-x)+c*(b-y)+dy]);
  if(prev)for(let i=0;i<p.length;i++)dx=Math.max(dx,prev[i][0]+1e-6-q[i][0]);
  for(const v of q)v[0]+=dx;
  return q;
}
// One independent relinearization per five snapshots of the original
// reported prefix. Never treat the last posterior as an independent prior.
// Use the current map support and latest pose correction between updates.
// Memory O(T*(N+E) + M²); time O(T*(N+E)*201 + M³) per solve, M=66.
export function createCoupled(n,direct,arm,prior,net,inspect){
  const rows=[];
  if(n!==10||direct||arm!=='hybrid')throw new RangeError('Expected ten echo-only vehicles');
  let prev,z,dy,cache,incomplete=false;
  // Retain reference identity between map changes for mapUpdated.
  function shifted(lines){
    if(!cache.has(lines))cache.set(lines,applyFusion(lines,dy));
    return cache.get(lines);
  }
  return (wire,base)=>{
    const p=base.estimatedPoses;
    incomplete ||= p?.length!==n||p.some(q=>!q?.every(Number.isFinite));
    if(incomplete)return base;
    rows.push({poses:p,edges:edgesOf(n,wire.configs)});
    if(wire.t%5===0&&base.curves.length){
      const sys=system(rows,base.curves,direct);
      const fit=condition(sys,arm,prior,net,!!inspect);
      z=fit.z;cache=new WeakMap();
      if(inspect)inspect(wire.t,sys,fit);
      dy=Float64Array.from({length:101},(_,k)=>k%2?.5*(z[(k-1)/2]+z[(k+1)/2]):z[k/2]);
    }
    prev=z?move(p,z[60],z[65],z[55],prev):p;
    if(!z)return base;
    const curves=shifted(base.curves),out={...base,estimatedPoses:prev,curves};
    for(const key of ['supportedCurves','interpolatedCurves']){
      if(base[key])out[key]=shifted(base[key]);
    }
    return out;
  };
}
