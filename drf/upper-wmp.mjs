// For a surveyed fleet R is diagonal. With H = A^T R^-1 A, solve
// (I + P H) [delta, Pnew] = [P A^T R^-1 residual, P] in only three dimensions.
// M is the number of matched observations, work O(M) and scratch O(1).
import {PSPT, validateMeasuredSnapshot} from './pspt.mjs';
import {EchoMultiplicity} from './echo-multiplicity.mjs';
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

// A receiver that becomes active later must see every earlier packet in order.
// Each tracker consumes each measured snapshot at most once, with O(T) packet references.
export class UpperWallTracker {
 constructor(options,sigmaD) {
  this.options=options;
  this.multiplicity=new EchoMultiplicity(sigmaD);
  this.history=[];
 }
 observe(snapshot) {
  if(snapshot.t!==this.history.length+1)throw new RangeError('Expected consecutive measured snapshots from t=1');
  const wire=validateMeasuredSnapshot(snapshot);
  this.multiplicity.observe(wire);
  this.history.push(wire);
 }
 get original() {return this.multiplicity.multiple;}
 get groups() {return this.active?.groups??[];}
 report() {
  this.active=this.original
   ? (this.full??=new PSPT(this.options,{densityOnly:true}))
   : (this.compact??=new UpperWMP({...this.options,nx:100,ny:100},2));
  for(let i=this.active.last_t??0;i<this.history.length;i++)this.active.observe(this.history[i]);
  return this.active.report();
 }
 step(wire) {
  this.observe(wire);
  return this.report();
 }
}
