import {linear,mean,swish} from './causal-refinement.mjs';

// A normalized stress update for the pair distances of one instant. The
// formation centroid is held fixed. Missing edges have zero weight.
export function measuredShape(poses,ranges){
 const n=poses.length,center=mean(poses),prior=poses.map(p=>[p[0]-center[0],p[1]-center[1]]);
 let q=prior.map(p=>p.slice());
 for(let iter=0;iter<18;iter++){
  const grad=poses.map(()=>[0,0]);
  for(const {i,j,dHat} of ranges){
   if(!(dHat>0))continue;
   const a=i-1,b=j-1,dx=q[a][0]-q[b][0],dy=q[a][1]-q[b][1],dist=Math.max(.04,Math.hypot(dx,dy));
   const v=Math.max(-2,Math.min(2,(dHat-dist)/dist));
   grad[a][0]+=v*dx;grad[b][0]-=v*dx;grad[a][1]+=v*dy;grad[b][1]-=v*dy;
  }
  q=q.map((p,i)=>p.map((x,k)=>x+.72*grad[i][k]/n+.025*(prior[i][k]-x)));
 }
 return q;
}
export class GaugeCorrection {
 constructor(weights,mode='map'){this.w=weights;this.mode=mode;}
 step(wire,p,h){
  const w=this.w,n=p.length,c=mean(p),q=measuredShape(p,wire.slamDirectRanges??[]);
  const sums=[0,0,0,0];
  for(const [i,[x,y]] of q.entries()){
   sums[0]+=x*x/n;sums[1]+=y*y/n;sums[2]+=x*y/n;sums[3]+=Math.hypot(p[i][0]-c[0]-x,p[i][1]-c[1]-y)/n;
  }
  const f=[...mean(h),...h[0].map((_,k)=>Math.max(...h.map(a=>a[k]))),...h[0],
   Math.sqrt(sums[0])/15,Math.sqrt(sums[1])/9,sums[2]/100,sums[3]/5,q[0][0]/15,q[0][1]/9];
  const z=linear(w,'out',linear(w,'features.2',linear(w,'features.0',f,swish),swish));
  const first=!this.start;if(first)this.start={c,orig:[],shift:[]};
  const branches=[1,-1].map((sign,j)=>{
   const a=Math.PI*Math.tanh(z[j]),co=Math.cos(a),si=Math.sin(a);
   const shape=q.map(([x,y])=>[x*co-sign*y*si,x*si+sign*y*co]);
   const shift=[0,1].map(k=>[14,12][k]*Math.tanh(z[2+k])+(2*j-1)*[8,7][k]*Math.tanh(z[4+k]));
   if(first){this.start.orig[j]=[p[0][0]-shape[0][0],p[0][1]-shape[0][1]];this.start.shift[j]=shift;}
   const centroid=c.map((v,k)=>v-this.start.c[k]+this.start.orig[j][k]+shift[k]-this.start.shift[j][k]);
   return shape.map(v=>v.map((x,k)=>x+centroid[k]));
  });
  if(this.mode==='map')return branches[z[6]>=z[7]?0:1];
  const p0=1/(1+Math.exp(z[7]-z[6]));
  return branches[0].map((a,i)=>a.map((v,k)=>p0*v+(1-p0)*branches[1][i][k]));
 }
}
