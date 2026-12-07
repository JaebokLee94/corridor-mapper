import {DirectFeatures} from './features.mjs';
const affine=(x,l)=>l.w.map((w,j)=>w.reduce((s,v,i)=>s+v*x[i],l.b[j]));
const relu=x=>x.map(v=>Math.max(0,v));
const pool=rows=>rows[0].map((_,k)=>rows.reduce((s,r)=>s+r[k],0)/rows.length);
export class DirectVehicle{
 constructor(w,n,anchor){this.w=w;this.n=n;this.anchor=anchor.slice();this.feat=new DirectFeatures(n,anchor);this.h=Array.from({length:n},()=>Array(w.enc.b.length).fill(0));this.t=0;}
 step(wire){
  const {f,d}=this.feat.step(wire),w=this.w;
  const v=f.map(x=>relu(affine(x,w.enc))),p=pool(v),g=w.gru,dim=this.h[0].length;
  this.h=this.h.map((old,i)=>{
   const x=affine([...v[i],...p],{w:g.weight_ih_l0,b:g.bias_ih_l0}),h=affine(old,{w:g.weight_hh_l0,b:g.bias_hh_l0});
   return old.map((s,k)=>{
    const reset=1/(1+Math.exp(-x[k]-h[k])),z=1/(1+Math.exp(-x[dim+k]-h[dim+k]));
    return s*z+(1-z)*Math.tanh(x[2*dim+k]+reset*h[2*dim+k]);
   });
  });
  const hp=pool(this.h);
  let q=this.h.map((h,i)=>{
   const y=affine(relu(affine([...h,...hp,...v[i]],w.hidden)),w.out);
   return [6*y[0],6*y[1]];
  });
  for(let pass=0;pass<3;pass++)q=q.map((a,i)=>{
   let gx=0,gy=0,num=0;for(let j=0;j<q.length;j++)if(d[i][j]>0){
    const dx=a[0]-q[j][0],dy=a[1]-q[j][1],s=Math.sqrt(dx*dx+dy*dy+.04),e=Math.max(-4,Math.min(4,s-d[i][j]))/s;
    gx+=e*dx;gy+=e*dy;num++;
   }
   return [a[0]-.32*gx/Math.max(1,num),a[1]-.32*gy/Math.max(1,num)];
  });
  this.zero??=q[0].slice();const t=this.t++;
  const result=q.map(([x,y],i)=>[Math.max(this.last?this.last[i][0]+.015:-Infinity,this.anchor[0]+.94*t+x-this.zero[0]),this.anchor[1]+y-this.zero[1]]);
  this.last=result;this.lastFeatures=f;return result;
 }
}
