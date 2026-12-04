// Translation-equivariant graph encoder and two causal attention blocks.
// One call per observed packet: raw lengths [pairs], world proposal [fleet,2].
// Per step: O(N²*H²+N*(H²+T*H)); key/value cache stores O(T*N*H).
const mean=a=>Array.from({length:a[0].length},(_,j)=>a.reduce((s,v)=>s+v[j],0)/a.length);
const add=(a,b)=>a.map((v,k)=>v+b[k]);
const clamp=(v,limit)=>Math.max(-limit,Math.min(limit,v));
const swish=x=>x/(1+Math.exp(-x));
// Abramowitz & Stegun 7.1.26, absolute erf error below 1.5e-7.
function gelu(x){
 const z=Math.abs(x)/Math.SQRT2,t=1/(1+.3275911*z);
 const erf=1-(((((1.061405429*t-1.453152027)*t)+1.421413741)*t-.284496736)*t+.254829592)*t*Math.exp(-z*z);
 return .5*x*(1+Math.sign(x)*erf);
}
function linear(w,key,a,activation){
 const matrix=w[key+'.weight'],bias=w[key+'.bias'];
 return matrix.map((row,j)=>{
  let s=bias[j];for(let k=0;k<a.length;k++)s+=a[k]*row[k];
  return activation?activation(s):s;
 });
}
function norm(w,key,x){
 const m=x.reduce((a,b)=>a+b,0)/x.length,v=x.reduce((a,b)=>a+(b-m)**2,0)/x.length;
 const scale=1/Math.sqrt(v+1e-5),weight=w[key+'.weight'],bias=w[key+'.bias'];
 return x.map((q,k)=>(q-m)*scale*weight[k]+bias[k]);
}
function past(history,lag,item){return history.length?history[Math.max(0,history.length-lag)]:item;}
function append(history,item,keep){history.push(item);if(history.length>keep)history.shift();}
function attend(q,keys,values){
 const out=Array(48).fill(0);
 for(let h=0;h<4;h++){
  const offset=12*h,logits=keys.map(key=>{
   let s=0;for(let k=offset;k<offset+12;k++)s+=q[k]*key[k];return s/Math.sqrt(12);
  });
  let max=-Infinity;for(const v of logits)max=Math.max(max,v);
  let sum=0;const ex=logits.map(v=>{const e=Math.exp(v-max);sum+=e;return e;});
  ex.forEach((e,i)=>{const gain=e/sum,vec=values[i];for(let k=offset;k<offset+12;k++)out[k]+=gain*vec[k];});
 }
 return out;
}
export class CausalRefinement {
 constructor(weights,direct=false){
  this.w=weights;this.direct=direct;this.frames=[];this.prior=[];
  this.convs=[[],[]];this.attention=[[],[]];
 }
 step(wire,poses){
  const w=this.w,n=poses.length,first=!this.start;
  if(first)this.start=poses.map(p=>p.slice());
  const raw=Array.from({length:n},()=>Array(n)),links=[];
  for(const c of wire.configs){
   const i=c.i-1,j=c.j-1,v=c.paths.map(p=>p.dHat).filter(p=>Number.isFinite(p)&&p>0).sort((a,b)=>a-b);
   const x=[v.length,v[0]??0,v[1]??v[0]??0,v[Math.floor((v.length-1)/2)]??0,v.at(-1)??0,0];
   raw[i][j]=raw[j][i]=x;links.push([i,j]);
  }
  if(this.direct)for(const c of wire.slamDirectRanges??[])if(raw[c.i-1]?.[c.j-1])raw[c.i-1][c.j-1][5]=c.dHat;
  const old=[1,5,16].map(lag=>past(this.frames,lag,raw)),p0=past(this.prior,4,poses),ctr=mean(poses);
  const g=poses.map((p,i)=>[(p[0]-ctr[0])/16,(p[1]-ctr[1])/8,(p[0]-p0[i][0])/4,(p[1]-p0[i][1])/4]);
  const sum=Array.from({length:n},()=>Array(32).fill(0)),max=sum.map(r=>r.slice());
  for(const [i,j] of links){
   const src=raw[i][j],scale=[4,36,36,36,36,24],f=src.map((v,k)=>v/scale[k]);
   for(const m of old){
    const ref=m[i][j]??src;
    for(let k=0;k<6;k++)f.push(clamp((src[k]-ref[k])/[3,6,6,6,6,5][k],6));
   }
   for(const [a,b] of [[i,j],[j,i]]){
    const v=linear(w,'edge.2',linear(w,'edge.0',[...f,...g[a],...g[b]].map(x=>clamp(x,9)),swish),swish);
    for(let k=0;k<32;k++){sum[a][k]+=v[k]/(n-1);max[a][k]=Math.max(max[a][k],v[k]);}
   }
  }
  append(this.frames,raw,16);append(this.prior,poses.map(p=>p.slice()),4);
  let h=poses.map((p,i)=>linear(w,'embed',[...sum[i],...max[i],...g[i],(p[0]-this.start[i][0])/36,(p[1]-this.start[i][1])/10]));
  const fleet=mean(h);
  h=h.map(x=>add(x,linear(w,'graph.2',linear(w,'graph.0',[...x,...fleet],swish))));
  for(const [k,lag] of [1,4].entries()){
   const cache=this.convs[k],p=past(cache,lag,h),q=past(cache,2*lag,h),old=h;
   h=h.map((x,i)=>add(x,linear(w,'convs.'+k,[...x,...p[i],...q[i]],z=>.5*Math.tanh(z))));
   append(cache,old,2*lag);
  }
  for(let k=0;k<2;k++){
   const key='blocks.'+k+'.',cache=this.attention[k];
   h=h.map((x,i)=>{
    const c=cache[i]??(cache[i]={keys:[],values:[]}),all=linear(w,key+'qkv',norm(w,key+'norm1',x));
    c.keys.push(all.slice(48,96));c.values.push(all.slice(96));
    const a=add(x,linear(w,key+'proj',attend(all.slice(0,48),c.keys,c.values)));
    return add(a,linear(w,key+'ff.2',linear(w,key+'ff.0',norm(w,key+'norm2',a),gelu)));
   });
  }
  this.lastHidden=h;
  return h.map((x,i)=>{
   if(first&&(!this.direct||i===0))return poses[i].slice();
   const d=linear(w,'out',x,Math.tanh);return [poses[i][0]+d[0]*(this.direct?22:9),poses[i][1]+d[1]*(this.direct?14:8)];
  });
 }
}
export {linear,mean,swish};
