// Recurrent calibrated residual in metres on the two range-geometry hypotheses.
const affine=(x,l)=>l.w.map((w,j)=>w.reduce((s,v,i)=>s+v*x[i],l.b[j]));
const average=rows=>rows[0].map((_,i)=>rows.reduce((s,r)=>s+r[i],0)/rows.length);
export class PoseRefinement{
 constructor(w,n){this.w=w;this.h=Array.from({length:n},()=>Array(w.enc.b.length).fill(0));}
 step(x,q){
  const w=this.w,g=w.gru,v=x.map(row=>affine(row,w.enc).map(z=>Math.max(0,z))),p=average(v),dim=this.h[0].length;
  this.h=this.h.map((old,i)=>{
   const a=affine([...v[i],...p],{w:g.weight_ih_l0,b:g.bias_ih_l0}),b=affine(old,{w:g.weight_hh_l0,b:g.bias_hh_l0});
   return old.map((s,k)=>{const r=1/(1+Math.exp(-a[k]-b[k])),z=1/(1+Math.exp(-a[dim+k]-b[dim+k]));return z*s+(1-z)*Math.tanh(a[2*dim+k]+r*b[2*dim+k]);});
  });
  const hp=average(this.h),d=this.h.map(row=>affine([...row,...hp],w.head).map(v=>6*Math.tanh(v)));
  this.zero??=d[0].slice();
  const result=q.map((p,i)=>[Math.max(this.last?this.last[i][0]+.015:-Infinity,p[0]+d[i][0]-this.zero[0]),p[1]+d[i][1]-this.zero[1]]);
  this.last=result;return result;
 }
}
