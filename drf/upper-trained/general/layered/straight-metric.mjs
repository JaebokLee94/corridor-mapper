// Straight tracks retain each vehicle's lateral coordinate. Noisy optical
// pair products and direct ranges update its relative lane in anchor axes.
// O(V^3) for the optical triangle averages, O(V*40^2) for the recurrent head.
const mean=a=>a.reduce((s,v)=>s+v,0)/a.length;
const affine=(x,w,b)=>w.map((r,i)=>r.reduce((s,v,j)=>s+v*x[j],b[i]));
export class MetricLanes{
 constructor(w,n,anchor){this.w=w;this.anchor=anchor.slice();this.t=0;this.states=Array.from({length:n},()=>Array(40).fill(0));this.h=Array(n).fill(0);this.num=Array(n).fill(0);this.d=Array(n).fill(0);}
 step(q,e){
  const n=q.length,t=++this.t,rel=q.map(p=>[p[0]-q[0][0],p[1]-q[0][1]]);
  this.initial??=rel;const z=e.map(row=>row.map(v=>v[4]>0?.5*Math.sqrt(Math.max(0,v[0]**2-v[5]**2)):0));
  const ht=z.map((r,i)=>{
   let sum=0,count=0;
   for(let j=0;j<n;j++)for(let k=0;k<n;k++)if(r[j]*r[k]>0&&z[j][k]>.05){sum+=Math.min(24,r[j]*r[k]/z[j][k]);count++;}
   return count?sum/count:r.reduce((s,v)=>s+v,0)/Math.max(1,e[i].filter(v=>v[4]>0).length);
  });
  const f=q.map((p,i)=>{
   const dist=e[i].map(v=>v[5]),d=dist[0],dh=ht[0]-ht[i],hit=ht[i]>0&&ht[0]>0;this.d[i]+=d;
   if(hit){this.h[i]+=dh;this.num[i]++;}
   return [...rel[i].map(v=>v/5),...this.initial[i].map(v=>v/5),d/6,this.d[i]/(6*t),mean(dist)/6,Math.max(...dist)/8,(d-this.d[i]/t)/2,
    +hit,dh/4,this.h[i]/(4*Math.max(1,this.num[i])),e[i].filter(v=>v[4]>0).length/n,ht[i]/8,(t/100),+(n===10),this.anchor[0]/5,this.anchor[1]/25].map(v=>Math.max(-8,Math.min(8,v)));
  });
  const a=f.map(v=>affine(v,this.w.enc.w,this.w.enc.b).map(x=>Math.max(0,x))),pool=a[0].map((_,j)=>mean(a.map(v=>v[j]))),g=this.w.gru;
  this.states=this.states.map((s,i)=>{
   const u=affine([...a[i],...pool],g.weight_ih_l0,g.bias_ih_l0),v=affine(s,g.weight_hh_l0,g.bias_hh_l0);
   return s.map((old,j)=>{
    const r=1/(1+Math.exp(-u[j]-v[j])),z=1/(1+Math.exp(-u[40+j]-v[40+j]));
    return z*old+(1-z)*Math.tanh(u[80+j]+r*v[80+j]);
   });
  });
  const gpool=this.states[0].map((_,j)=>mean(this.states.map(v=>v[j])));
  const delta=this.states.map(v=>affine([...v,...gpool],this.w.head.w,this.w.head.b).map(x=>4*Math.tanh(x)));
  const offset=rel.map((p,i)=>p.map((v,j)=>v+delta[i][j]-delta[0][j]));
  const mx=mean(q.map(v=>v[0])),cx=mean(offset.map(v=>v[0])),raw=offset.map(v=>mx+v[0]-cx);
  this.bias??=this.anchor[0]-raw[0];
  const x=raw.map((v,j)=>this.last?this.last[j]+Math.max(.015,v-this.previous[j]):v+this.bias);
  if(t===1)x[0]=this.anchor[0];
  this.previous=raw;this.last=x;
  return x.map((v,i)=>[v,this.anchor[1]+offset[i][1]]);
 }
}
