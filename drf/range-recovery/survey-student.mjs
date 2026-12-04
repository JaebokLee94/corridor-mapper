// Causal Direct-only proposal. h[V][48], p[V][2] from the already computed
// Direct specialist, and first-frame metric shape [V][2] relative to V1.
// Shape may be supplied by the incumbent's direct-range projection routine.
import {linear,mean,swish} from './causal-refinement.mjs';
function lifted2(a,b,div){return a.map((v,k)=>(v-b[k])/div);}
function save(cache,x,limit){cache.push(x);if(cache.length>limit)cache.shift();}
function back(cache,lag,now){return cache.length?cache[Math.max(0,cache.length-lag)]:now;}
export class InitialSurveyStudent{
 constructor(weights,{shape='free'}={}){
  this.w=weights;this.shape=shape;this.pos=[];this.temporal=[[],[],[]];this.t=0;
 }
 step(h,world,initialMeasuredShape){
  const w=this.w,first=this.t++===0;
  if(first){
   this.anchor=world[0].slice();this.initial=initialMeasuredShape.map(p=>p.map((v,k)=>v-initialMeasuredShape[0][k]));
   this.firstH=h.map(x=>x.slice());
  }
  const p=world.map(pt=>pt.map((v,k)=>v-this.anchor[k]));
  if(first)this.p0=p;
  const c=mean(p),past4=back(this.pos,4,p),past12=back(this.pos,12,p),a=this.initial,p0=this.p0;
  let z=h.map((row,i)=>{
   const f=[...row,...this.firstH[i],...a[i].map(v=>v/15),...p0[i].map(v=>v/15),...lifted2(p[i],c,15),...lifted2(p[i],p0[i],32),...lifted2(p[i],past4[i],4),...lifted2(p[i],past12[i],12)];
   return linear(w,'enc.2',linear(w,'enc.0',f,swish));
  });
  save(this.pos,p,12);
  const m=mean(z),anchor=z[0];
  z=z.map(row=>linear(w,'graph.2',linear(w,'graph.0',[...row,...m,...anchor],swish)).map((v,k)=>row[k]+v));
  for(const [k,lag] of [1,5,20].entries()){
   const c=this.temporal[k],past1=back(c,lag,z),past2=back(c,2*lag,z),old=z;
   z=z.map((row,i)=>linear(w,'temporal.'+k,[...row,...past1[i],...past2[i]],Math.tanh).map((v,j)=>row[j]+.5*v));save(c,old,2*lag);
  }
  if(first)this.sums=z.map(row=>row.slice());else z.forEach((row,i)=>row.forEach((v,j)=>this.sums[i][j]+=v));
  const fleet=mean(z),origin=z[0];
  z=z.map((row,i)=>linear(w,'read.2',linear(w,'read.0',[...row,...this.sums[i].map(v=>v/this.t),...fleet,...origin],swish)));
  const offsets=z.map(row=>linear(w,'start',row,Math.tanh)),offset0=offsets[0];
  let starts;
  if(this.shape==='rigid'){
   const avg=mean(z),maximum=avg.map((_,k)=>Math.max(...z.map(row=>row[k]))),q=linear(w,'reg.2',linear(w,'reg.0',[...avg,...maximum,...z[0]],swish));
   const c=[0,1].map(k=>Math.cos(Math.PI*Math.tanh(q[k]))),s=[0,1].map(k=>Math.sin(Math.PI*Math.tanh(q[k]))),prob=1/(1+Math.exp(-q[2]));
   starts=a.map(([x,y],i)=>{
    const aa=[x*c[0]-y*s[0],x*s[0]+y*c[0]],bb=[x*c[1]+y*s[1],x*s[1]-y*c[1]];
    return aa.map((v,k)=>prob*v+(1-prob)*bb[k]+2*(offsets[i][k]-offset0[k]));
   });
  }else starts=p0.map((row,i)=>row.map((v,k)=>v+16*(offsets[i][k]-offset0[k])));
  const d=z.map((row,i)=>linear(w,'move.2',linear(w,'move.0',[...row,...starts[i].map(v=>v/15),...lifted2(starts[i],p0[i],12),...lifted2(p[i],p0[i],32)],swish),Math.tanh).map((v,k)=>v*[12,10][k]));
  if(first)this.firstMotion=d;
  return {starts:starts.map(row=>row.map((v,k)=>v+this.anchor[k])),poses:starts.map((row,i)=>row.map((v,k)=>v+this.anchor[k]+p[i][k]-p0[i][k]+d[i][k]-this.firstMotion[i][k]))};
 }
}
