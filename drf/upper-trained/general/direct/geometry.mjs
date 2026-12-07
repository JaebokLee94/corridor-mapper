import {recoverRangeShape} from '../../../range-recovery/survey-shape.mjs';

// Proximal range-stress filter. Inputs: causal world pose proposal, noisy current
// pair distances, and V1's sole initial survey. Each projected iteration enforces
// x_i(t) >= x_i(t-1) + epsilon. The very same V-by-2 state feeds the wall model.
const clip=(x,lo,hi)=>Math.max(lo,Math.min(hi,x));
export class ForwardRangeFilter{
 constructor(anchor,n,sigma,config){
  this.anchor=anchor.slice();this.n=n;this.sd=Math.max(.000001,sigma);this.cfg=config;
 }
 step(raw,ranges,shift=[0,0]){
  const {sd,cfg,n}=this,prev=this.previous;
  const usable=ranges.filter(({i,j,dHat})=>i>=1&&j<=n&&i<j&&Number.isFinite(dHat)&&dHat>0);
  const prior=raw.map((p,i)=>p.map((v,k)=>{
   const a=v+shift[k];return prev?(1-cfg.damping)*a+cfg.damping*(prev[i][k]+this.velocity[i][k]):a;
  }));
  const lower=prev?.map(p=>p[0]+Math.max(1e-5,Math.abs(p[0])*8*Number.EPSILON));
  const projected=recoverRangeShape(prior,usable,{first:!prev,sd,priorSD:cfg.priorSD});
  let p=projected.map((q,i)=>[lower?Math.max(lower[i],q[0]):q[0],q[1]]);
  // A clipped fleet no longer exactly realizes the EDM. Reconcile range residuals
  // in the feasible set; a Huber weight limits the influence of a bad link.
  if(lower && projected.some((q,i)=>q[0]<lower[i])){
   const precision=(sd/cfg.priorSD)**2;
   for(let it=0;it<8;it++){
    const dx=p.map((q,i)=>[(prior[i][0]-q[0])*precision,(prior[i][1]-q[1])*precision,precision]);
    for(const {i:ii,j:jj,dHat} of usable){
     const i=ii-1,j=jj-1,x=p[i][0]-p[j][0],y=p[i][1]-p[j][1],d=Math.hypot(x,y);
     if(d<1e-8)continue;
     const residual=dHat-d,w=1/Math.hypot(1,residual/(2*sd)),a=w*residual/d;
     for(const [k,v] of [[i,1],[j,-1]]){dx[k][0]+=v*a*x;dx[k][1]+=v*a*y;dx[k][2]+=w;}
    }
    p=p.map(([x,y],i)=>[Math.max(lower[i],x+.65*dx[i][0]/dx[i][2]),y+.65*dx[i][1]/dx[i][2]]);
   }
  }
  if(!prev){p[0]=this.anchor.slice();this.velocity=Array.from({length:n},()=>[cfg.initialSpeed,0]);}
  else this.velocity=p.map((q,i)=>q.map((z,k)=>.72*this.velocity[i][k]+.28*clip(z-prev[i][k],-3,3)));
  this.previous=p;return p.map(q=>q.slice());
 }
}
