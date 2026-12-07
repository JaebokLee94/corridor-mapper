// Common vertical displacement from the current plane slope likelihood. Each
// ray pair independently predicts a wall height; their spread scores the slope.
// Inputs are only current returns, an online position estimate and its history.
const slopes=Array.from({length:33},(_,i)=>(i-16)/10);
const avg=a=>a.reduce((s,v)=>s+v,0)/a.length;
function fitOffsets(x,lane,edges,direct,initial){
 const candidates=slopes.map(k=>{
  const z=initial?lane.map((v,i)=>v-k*x[i]):lane,heights=[];
  let pairs=0,shapeError=0;
  for(let i=0;i<x.length;i++)for(let j=i+1;j<x.length;j++){
   const e=edges[i][j],dx=x[i]-x[j],dy=z[i]-z[j],shape=dx*dx+(k*dx+dy)**2;
   pairs++;if(direct)shapeError+=Math.min(3,Math.abs(Math.sqrt(shape)-e[5]));
   const root=dy*dy+(1+k*k)*(e[0]*e[0]-(direct?e[5]*e[5]:shape));
   if(e[4]&&root>0)heights.push(.5*(z[i]+z[j]+Math.sqrt(root)));
  }
  const mean=heights.length?avg(heights):0;
  let sum=0,w=0;for(const h of heights){const v=1/(1+(h-mean)**2);sum+=v*h;w+=v;}
  const centre=sum/Math.max(1,w),res=heights.length?avg(heights.map(h=>Math.min(3,Math.abs(h-centre)))):0;
  return {k,centre,res,cost:res+.4*(1-heights.length/pairs)+(direct?.52*shapeError/pairs:0)};
 });
 const f=[];
 for(const rate of [2,6,16]){
  const p=candidates.map(c=>Math.exp(-rate*c.cost-.36*c.k**2)),den=p.reduce((a,b)=>a+b,0);
  for(const values of [c=>c.k,c=>c.k**2,c=>c.centre/10,c=>c.res])f.push(candidates.reduce((a,c,j)=>a+p[j]*values(c),0)/den);
 }
 return f;
}
const affine=(x,w,b)=>w.map((v,i)=>v.reduce((z,a,k)=>z+a*x[k],b[i]));
export class WallProfileMotion{
 constructor(weights,kind,direct){this.w=weights;this.sign=kind==='lower'?-1:1;this.kind=kind;this.direct=direct;this.hidden=Array(48).fill(0);this.shift=0;this.seen=false;}
 step(q,e){
  const n=q.length,cx=avg(q.map(p=>p[0])),cy=avg(q.map(p=>p[1])),x=q.map(p=>p[0]-cx);
  const dx=this.previousX===undefined?0:cx-this.previousX;this.previousX=cx;
  if(!this.lane){
   this.y0=cy;const y=q.map(p=>this.sign*(p[1]-cy));
   this.slope=fitOffsets(x,y,e,this.direct,true)[4];this.lane=y.map((v,i)=>v-this.slope*x[i]);
  }
  const count=e.reduce((s,r,i)=>s+r.slice(i+1).filter(v=>v[4]>0).length,0)/(n*(n-1)/2);this.seen||=count>0;
  const f=[...fitOffsets(x,this.lane,e,this.direct,false),this.slope,dx,this.sign*(cy-this.y0)/10,count,+this.direct,+(n===10),+(this.kind==='both'),+(this.kind==='straight'),this.sign];
  const g=this.w.gru,v=affine(f,this.w.enc.w,this.w.enc.b).map(a=>Math.max(0,a));
  const a=affine(v,g.weight_ih_l0,g.bias_ih_l0),b=affine(this.hidden,g.weight_hh_l0,g.bias_hh_l0);
  this.hidden=this.hidden.map((p,i)=>{
   const r=1/(1+Math.exp(-a[i]-b[i])),z=1/(1+Math.exp(-a[i+48]-b[i+48]));
   return z*p+(1-z)*Math.tanh(a[i+96]+r*b[i+96]);
  });
  const [l,s]=affine(this.hidden,this.w.head.w,this.w.head.b).map(v=>this.seen?Math.tanh(v):0);
  if(this.origin===undefined)this.origin=l;
  this.shift+=.28*s*dx;
  const delta=this.kind==='straight'?0:this.sign*(8*(l-this.origin)+this.shift);
  return q.map(([x,y])=>[x,y+delta]);
 }
}
