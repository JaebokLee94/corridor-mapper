// For a surveyed fleet R is diagonal. With H = A^T R^-1 A, solve
// (I + P H) [delta, Pnew] = [P A^T R^-1 residual, P] in only three dimensions.
// M is the number of matched observations, work O(M) and scratch O(1).
import {PSPT} from './pspt.mjs';
import {solve} from './pspt-math.mjs';
export class UpperWMP extends PSPT {
 constructor(options,interval=1) {super(options,{densityOnly:true});this.birthInterval=interval;}
 _births(t,vehicles){if((t-1)%this.birthInterval===0)super._births(t,vehicles);}
 _kf(s,comps){
  if(comps.length<4 || this.geometryUpdate!=='ekf' || comps.some(([c])=>!c.zeroPose))return super._kf(s,comps);
  const h=[[0,0,0],[0,0,0],[0,0,0]],b=[0,0,0];
  for(const [,mass,variance,residual,pred] of comps){
    const a=pred[2],w=mass/variance;
    for(let k=0;k<3;k++){
      const v=w*a[k];b[k]+=v*residual;
      for(let j=0;j<3;j++)h[k][j]+=v*a[j];
    }
  }
  const rhs=s.P.map(row=>[row[0]*b[0]+row[1]*b[1]+row[2]*b[2],...row]);
  const a=s.P.map((r,i)=>[0,1,2].map(j=>(i===j?1:0)+r[0]*h[0][j]+r[1]*h[1][j]+r[2]*h[2][j]));
  const fit=solve(a,rhs);s.P=fit.map(row=>row.slice(1));s.x=s.x.map((v,i)=>v+fit[i][0]);
  if(![...s.x,...s.P.flat()].every(Number.isFinite))throw new RangeError("PSPT KF produced a nonfinite state");
 }
}
