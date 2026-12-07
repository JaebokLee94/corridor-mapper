// Input only current/past labelled range measurements, initial V1 position+bearing.
// Canonical shape is registered to its own previous estimate; no global axes, actual
// velocity or subsequent heading is provided. All distances in metres.
import {rangeShape} from '../../slam-direct-ranges.mjs';
const mean=a=>a.length?a.reduce((s,v)=>s+v,0)/a.length:0;
const clip=(x,a,b)=>Math.max(a,Math.min(b,x));
const median=a=>a.length?a.sort((x,y)=>x-y)[Math.floor(a.length/2)]:0;
const dot=(p,q)=>p[0]*q[0]+p[1]*q[1];
const roundoff = 64*Number.EPSILON;
function spansPlane(shape) {
  // All shapes are relative to V1. A nonzero cross product identifies handedness.
  const axis=shape.reduce((a,p)=>dot(p,p)>dot(a,a)?p:a);
  return shape.some(p=>Math.abs(axis[0]*p[1]-axis[1]*p[0])>roundoff*dot(axis,axis));
}
const squaredChange=(shape,reference)=>shape.reduce((sum,p,i)=>
  sum+(p[0]-reference[i][0])**2+(p[1]-reference[i][1])**2,0);
function register(shape,previous,lastPlanar){
  if(!previous)return shape;
  let best,loss=Infinity;
  // Roundoff is set by the coordinates being rotated, even when the residual is zero.
  const energy=points=>points.reduce((sum,p)=>sum+dot(p,p),0);
  const tolerance=roundoff*Math.max(1,energy(shape)+energy(previous));
  const cm=[0,1].map(k=>mean(shape.map(p=>p[k]))),pm=[0,1].map(k=>mean(previous.map(p=>p[k])));
  for(const flip of [-1,1]){
    let a=0,b=0;
    for(let i=0;i<shape.length;i++){
      const x=shape[i][0]-cm[0],y=flip*(shape[i][1]-cm[1]),u=previous[i][0]-pm[0],v=previous[i][1]-pm[1];
      a+=x*u+y*v;b+=x*v-y*u;
    }
    const ang=Math.atan2(b,a),c=Math.cos(ang),s=Math.sin(ang);
    const v=shape.map(([x,y])=>[c*x-s*flip*y,s*x+c*flip*y]);
    const err=squaredChange(v,previous);
    // A collinear predecessor cannot distinguish the two mirror images. Keep the
    // orientation nearest the last noncollinear formation; absent evidence, retain
    // the first candidate. Strict comparisons here can flip on a different CPU.
    const tied=best && Math.abs(err-loss)<=tolerance;
    const keepHandedness=tied && lastPlanar &&
      squaredChange(v,lastPlanar)<squaredChange(best,lastPlanar)-tolerance;
    if(!best || err<loss-tolerance || keepHandedness){loss=err;best=v;}
  }
  return best;
}
export class DirectFeatures{
  constructor(n,anchor,h){
    this.n=n;this.anchor=anchor.slice();this.h=h;this.ema=[];this.time=0;this.history=[];
  }
  step(wire){
    const t=this.time++,n=this.n;
    if(wire.t!==t+1)throw Error('Expected a consecutive sensor prefix');
    const direct=Array.from({length:n},()=>Array(n).fill(0)),echo=direct.map(r=>r.map(()=>[])),links=[];
    for(const {i,j,dHat} of wire.slamDirectRanges??[]){
      if(!Number.isFinite(dHat)||dHat<=0)continue;
      direct[i-1][j-1]=direct[j-1][i-1]=dHat;
      links.push({i:i-1,j:j-1,dHat,weight:1});
    }
    for(const {i,j,paths} of wire.configs){
      const r=paths.map(p=>p.dHat).filter(x=>Number.isFinite(x)&&x>0).sort((u,v)=>u-v);
      echo[i-1][j-1]=echo[j-1][i-1]=r;
    }
    const empty=Array.from({length:n},()=>[0,0]);
    const shape=rangeShape([{moves:empty,directRanges:links}],n);
    const q=shape?register(shape,this.prev,this.lastPlanar):this.prev??empty;
    if(shape && spansPlane(shape)) this.lastPlanar=q;
    this.prev=q;
    const C=[0,1].map(k=>mean(q.map(p=>p[k])));
    const z=direct.map((r,i)=>r.map((d,j)=>{
      const rho=echo[i][j].find(v=>v>d);
      return d>0&&rho?clip(.5*Math.sqrt(rho*rho-d*d),.1,110):0;
    }));
    const H=z.map((row,i)=>{
      const a=row.filter(v=>v>0);const tri=[];
      for(let j=0;j<n;j++)for(let k=j+1;k<n;k++)if(row[j]>0&&row[k]>0&&z[j][k]>0)tri.push(clip(row[j]*row[k]/z[j][k],0,100));
      return {h:tri.length?median(tri):mean(a),mean:mean(a),tri:tri.length,cnt:a.length};
    });
    // Apparent relative height from the above-wall image construction. Estimate its
    // orientation in the unregistered range shape; the second world axis remains ambiguous.
    let xx=1,xy=0,yy=1,xz=0,yz=0;const hmean=mean(H.filter(r=>r.cnt).map(r=>r.h));
    for(let i=0;i<n;i++)if(H[i].cnt){
      const x=q[i][0]-C[0],y=q[i][1]-C[1],h=hmean-H[i].h;
      xx+=x*x;xy+=x*y;yy+=y*y;xz+=x*h;yz+=y*h;
    }
    const det=xx*yy-xy*xy;let vx=(yy*xz-xy*yz)/det,vy=(xx*yz-xy*xz)/det;
    const norm=Math.hypot(vx,vy);if(norm>1){vx/=norm;vy/=norm;}
    const state=q.map(([x,y],i)=>{
      const d=direct[i].filter(v=>v>0),r=echo[i].flat(),ze=z[i].filter(v=>v>0);
      const first=echo[i].filter(v=>v.length).map(v=>v[0]),multip=echo[i].filter(v=>v.length>1).map(v=>v[1]-v[0]);
      const v=H[i],v1=H[0];
      return [x/20,y/20,(x-C[0])/20,(y-C[1])/20,direct[0][i]/20,mean(d)/20,Math.max(0,...d)/20,
        v.h/20,v.mean/20,(v1.h-v.h)/20,v.cnt/(n-1),v.tri/(1+v.tri),mean(first)/35,mean(multip)/15,
        r.length/((n-1)*4),ze.length?Math.min(...ze)/20:0,ze.length?Math.max(...ze)/20:0,
        (x*vx+y*vy)/20,Math.abs(x*vy-y*vx)/20,mean(echo[0][i])/35,z[0][i]/20];
    });
    if(t===0){this.first=state;this.ema=state.map(row=>row.slice());}
    this.history.push(state);if(this.history.length>9)this.history.shift();
    const c=Math.cos(this.h),s=Math.sin(this.h),ax=this.anchor[0]/30,ay=this.anchor[1]/30,half=t/50;
    const x=state.map((row,i)=>{
      const delta=row.map((v,j)=>v-this.first[i][j]),past=this.history[0][i];
      this.ema[i]=row.map((v,j)=>.84*this.ema[i][j]+.16*v);
      const inds=[0,1,4,5,7,8,9,10,12,16,17,19,20];
      return [i===0?1:0,n/10,c,s,ax,ay,half,half*c,half*s,Math.min(t,15)/15,vx,vy,...row,...inds.map(j=>delta[j]),
        ...inds.map(j=>row[j]-past[j]),...inds.map(j=>this.ema[i][j])].map(v=>clip(v,-8,8));
    });
    return {x,q};
  }
}
