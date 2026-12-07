// Causal posterior over five empirical entrance abscissa groups learned on
// upper-wall paths. The surveyed V1 uses its exact initial x-coordinate.
const aff=(x,l)=>l.w.map((w,j)=>w.reduce((s,v,i)=>s+v*x[i],l.b[j]));
const rel=x=>x.map(v=>Math.max(0,v)),avg=rows=>rows[0].map((_,j)=>rows.reduce((a,r)=>a+r[j],0)/rows.length);
export class EntranceRank{
 constructor(w,prior,n,anchor){this.w=w;this.prior=prior;this.a=anchor;this.h=Array.from({length:n},()=>Array(w.enc.b.length).fill(0));this.t=0;}
 step(f,d){
  const w=this.w,g=w.gru,v=f.map(r=>rel(aff(r,w.enc))),p=avg(v),H=p.length;
  this.h=this.h.map((old,i)=>{const x=aff([...v[i],...p],{w:g.weight_ih_l0,b:g.bias_ih_l0}),h=aff(old,{w:g.weight_hh_l0,b:g.bias_hh_l0});return old.map((a,j)=>{
   const r=1/(1+Math.exp(-x[j]-h[j])),z=1/(1+Math.exp(-x[H+j]-h[H+j]));return a*z+(1-z)*Math.tanh(x[2*H+j]+r*h[2*H+j]);});
  });
  const c=this.prior.centres,knots=this.prior.knots,t=this.t++,k=Math.min(knots.length-2,Math.floor(t/5)),a=knots[k],b=knots[k+1],r=Math.min(1,(t-a[0])/(b[0]-a[0])),at=j=>(1-r)*a[j]+r*b[j];
  const ac=c.reduce((j,x,i)=>Math.abs(this.a[0]-x)<Math.abs(this.a[0]-c[j])?i:j,0),hp=avg(this.h);
  const logits=this.h.map((h,i)=>{
   const z=aff(rel(aff([...h,...hp,...v[i]],w.hidden)),w.out),m=Math.max(...z.slice(0,5)),p=z.slice(0,5).map(v=>Math.exp(v-m)),mass=p.reduce((s,v)=>s+v,0);
   const start=i?c.reduce((s,v,j)=>s+v*p[j]/mass,0)+this.a[0]-c[ac]:this.a[0];
   return [at(2)+at(1)*start+2*at(3)*Math.tanh(z[5]),z];
  });
  if(!d)return logits.map(a=>a[0]);
  this.d0??=d.map(row=>row[0]);const row0=logits[0],gain=Math.min(1,10*t/99),move0=10*Math.tanh(row0[1][7])*gain;
  return logits.map(([x,e],i)=>{
   const y0=this.a[1]+this.d0[i]*Math.tanh(e[6]),move=10*Math.tanh(e[7])*gain,r=d[i][0];
   const dh=r>0?Math.sqrt(Math.max(.04,r*r-(x-row0[0])**2))*Math.tanh(e[8]):0;
   const prob=1/(1+Math.exp(-e[9]));return [x,prob*(this.a[1]+move0+dh)+(1-prob)*(y0+move)];
  });
 }
}
