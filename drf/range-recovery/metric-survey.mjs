// Causal reconstruction of the initially unregistered formation from a finite
// probability distribution on rotations and reflections. O(V²+V H²) per step;
// at observation 1, 8 and (optionally) 16, a single metric projection costs O(V³).
import {recoverRangeShape} from './survey-shape.mjs';
import {linear,mean,swish} from './causal-refinement.mjs';
const std=(rows,m)=>m.map((v,k)=>Math.sqrt(rows.reduce((s,r)=>s+(r[k]-v)**2,0)/rows.length));
const diff=(a,b,d)=>a.map((v,k)=>(v-b[k])/d);
function softmax(a){const m=Math.max(...a),z=a.map(v=>Math.exp(v-m)),d=z.reduce((s,x)=>s+x);return z.map(v=>v/d);}
function back(cache,lag,current){return cache.length?cache[Math.max(0,cache.length-lag)]:current;}
function push(cache,v,n){cache.push(v);if(cache.length>n)cache.shift();}
function relativeShape(prior,rows,n){
 const ranges=[];let index=0;
 for(let i=1;i<=n;i++)for(let j=i+1;j<=n;j++){
  const obs=[];for(let k=0;k<rows.length;k++)if(Number.isFinite(rows[k][index]))obs.push([k,rows[k][index]]);
  index++;if(!obs.length)continue;
  const centre=obs.reduce((s,p)=>s+p[0],0)/obs.length,variance=obs.reduce((s,p)=>s+(p[0]-centre)**2,0)/obs.length;
  const d=obs.reduce((s,[k,x])=>s+x*(1-(variance?centre*(k-centre)/variance:0))/obs.length,0);
  ranges.push({i,j,dHat:d});
 }
 const complete=ranges.length===n*(n-1)/2;
 const q=recoverRangeShape(prior,ranges,{first:true,priorSD:complete?null:.8});
 return q.map(p=>diff(p,q[0],1));
}
export class MetricSurvey{
 constructor(w,{mode='soft',maxWindow=16}={}){this.w=w;this.mode=mode;this.maxWindow=maxWindow;this.pos=[];this.temporal=[[],[],[]];this.ranges=[];this.stepNumber=0;}
 step(wire,h,world){
  const w=this.w,n=h.length,t=++this.stepNumber;
  if(t===1){this.anchor=world[0].slice();this.h0=h.map(x=>x.slice());}
  const p=world.map(x=>diff(x,this.anchor,1));if(t===1)this.p0=p;
  const d=new Map((wire.slamDirectRanges??[]).map(v=>[(v.i-1)*n+v.j-1,v.dHat])),val=new Map((wire.configs??[]).map(v=>[(v.i-1)*n+v.j-1,v.paths]));
  const raw=[],edges=[],direct=[];
  for(let i=0;i<n;i++)for(let j=i+1;j<n;j++){
   const k=i*n+j,a=(val.get(k)??[]).map(x=>x.dHat).filter(x=>x>0&&Number.isFinite(x)).sort((a,b)=>a-b);
   const z=[a.length,a[0]??0,a[1]??a[0]??0,a[Math.floor((a.length-1)/2)]??0,a.at(-1)??0,d.get(k)??0];
   raw.push(z.map((v,k)=>v/[4,36,36,36,36,25][k]));edges.push([i,j]);direct.push(d.get(k));
  }
  if(t<=this.maxWindow)this.ranges.push(direct);
  if(t===1||t===8||(t===16&&this.maxWindow>=16))this.shape=relativeShape(this.p0,this.ranges,n);
  if(t===1)this.initial=this.shape;
  const obs=Array.from({length:n},()=>[]),signed=obs.map(()=>[]);
  edges.forEach(([i,j],k)=>{
   const a=diff(this.initial[i],this.initial[j],1),den=1+Math.hypot(...a);
   for(const [v,sign] of [[i,1],[j,-1]]){
    obs[v].push(raw[k]);signed[v].push([...raw[k].map(x=>sign*x*a[0]/den),...raw[k].map(x=>sign*x*a[1]/den)]);
   }
  });
  const a=this.shape,mu=mean(p),p4=back(this.pos,4,p),p12=back(this.pos,12,p);
  let z=p.map((r,i)=>{
   const m=mean(obs[i]),s=std(obs[i],m);
   return linear(w,'enc.2',linear(w,'enc.0',[...h[i],...this.h0[i],...m,...s,...mean(signed[i]),...a[i].map(x=>x/15),...diff(r,mu,15),...diff(r,this.p0[i],32),...diff(r,p4[i],4),...diff(r,p12[i],12)],swish));
  });push(this.pos,p,12);
  const zm=mean(z),z0=z[0];z=z.map(r=>linear(w,'graph.2',linear(w,'graph.0',[...r,...zm,...z0],swish)).map((v,k)=>v+r[k]));
  const ac=mean(a),az=std(a,ac),m=mean(z),features=[...m,...std(z,m),...z[0]];
  for(let k=0;k<2;k++)features.push(...mean(z.map((row,i)=>row.map(v=>v*(a[i][k]-ac[k])/(1+az[k])))));
  let g=linear(w,'fleet',features,Math.tanh);
  for(const [i,lag] of [1,5,16].entries()){
   const c=this.temporal[i],v=linear(w,'temporal.'+i,[...g,...back(c,lag,g),...back(c,2*lag,g)],Math.tanh);push(c,g,2*lag);g=g.map((q,k)=>q+.5*v[k]);
  }
  const aWeight=Math.exp(Math.max(-4,Math.min(4,linear(w,'score',g)[0])));
  if(t===1){this.g0=g;this.weightSum=0;this.context=g.map(()=>0);}
  this.weightSum+=aWeight;g.forEach((v,k)=>this.context[k]+=aWeight*v);
  const logits=linear(w,'out.2',linear(w,'out.0',[...g,...this.context.map(v=>v/this.weightSum),...this.g0],swish));
  const joint=softmax(logits),m0=joint.slice(0,64).reduce((s,v)=>s+v),mass=this.mode==='soft'?m0:Number(m0>=.5);
  const angle=[0,1].map(j=>{const pr=softmax(logits.slice(64*j,64*(j+1)));const c=pr.reduce((s,v,k)=>s+v*w.cs[k][0],0),d=pr.reduce((s,v,k)=>s+v*w.cs[k][1],0),v=Math.max(.05,Math.hypot(c,d));return [c/v,d/v];});
  const loc=z.map(row=>linear(w,'local.2',linear(w,'local.0',[...row,...g],swish),Math.tanh).map(v=>.8*v));
  const [[c0,s0],[c1,s1]]=angle;
  return a.map(([x,y],i)=>[mass*(x*c0-y*s0)+(1-mass)*(x*c1+y*s1)+loc[i][0]-loc[0][0]+this.anchor[0],mass*(x*s0+y*c0)+(1-mass)*(x*s1-y*c1)+loc[i][1]-loc[0][1]+this.anchor[1]]);
 }
}
