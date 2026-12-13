import {makeGeometrySlam} from './geometry-slam.mjs?v=20261213-geometry&geom=2';

import {fixedAPs as fixed} from './ap-ranges.mjs?v=20261213-relay';

// Zero-based (receiver, AP, measured metres); -1 and -2 label surveyed fixed APs.
// A vehicle AP carries the last estimate, never a new survey. Ranges between
// two held poses are constant terms in the moving vehicles' objective.
function observations(ap,n,previous,t){
  const {stopped,ranges}=ap??(t===1?{stopped:[],ranges:[]}:{}),ids=new Set();
  const valid=i=>Number.isInteger(i)&&i>=0&&i<n;
  if(!Array.isArray(stopped)||!Array.isArray(ranges)||!Array.from(stopped).every(valid)||
     new Set(stopped).size!==stopped.length||t===1&&(stopped.length||ranges.length))
    throw new RangeError('Invalid AP observations');
  const held=new Set(stopped),rows=Array.from({length:n},()=>[]);
  for(const range of ranges){
    if(!Array.isArray(range)||range.length!==3)throw new RangeError('Invalid AP range');
    const [i,j,d]=range;
    const key=Math.min(i,j)*n+Math.max(i,j);
    if(!valid(i)||i===j||!(j===-1||j===-2||held.has(j))||!Number.isFinite(d)||ids.has(key))
      throw new RangeError('Invalid or duplicate AP range');
    ids.add(key);
    if(!held.has(i))rows[i].push([...(j<0?fixed[-1-j]:previous[j]),Math.max(0,d)]);
  }
  return {held,rows};
}

// Damped Gauss-Newton minimizes ||p-q||² / priorSd² + sum (||p-a||-d)² / sigma².
// With two circles the sign normal to their baseline is ambiguous. Seed from
// the nearer intersection as well as the continuity proposal. No global sign
// is imposed, so a mirror error can persist after a crossing.
function fit([qx,qy],rows,sigma,priorSd){
  const w=(sigma/priorSd)**2;
  const cost=(x,y)=>rows.reduce((s,[a,b,d])=>s+(Math.hypot(x-a,y-b)-d)**2,w*((x-qx)**2+(y-qy)**2));
  let x=qx,y=qy,score=cost(x,y);
  if(rows.length===2){
    const [[a,b,d],[u,v,r]]=rows,l=Math.hypot(u-a,v-b);
    if(l>1e-6){
      const ex=(u-a)/l,ey=(v-b)/l,m=(d*d-r*r+l*l)/(2*l);
      const h=Math.sqrt(Math.max(0,d*d-m*m))*((qy-b)*ex<(qx-a)*ey?-1:1);
      const X=a+m*ex-h*ey,Y=b+m*ey+h*ex,s=cost(X,Y);
      if(s<score){x=X;y=Y;score=s;}
    }
  }
  for(let step=0;step<4;step++){
    let a=w,b=0,c=w,g=w*(qx-x),h=w*(qy-y);
    for(const [ax,ay,d] of rows){
      const l=Math.max(1e-9,Math.hypot(x-ax,y-ay)),u=(x-ax)/l,v=(y-ay)/l;
      a+=u*u;b+=u*v;c+=v*v;g+=u*(d-l);h+=v*(d-l);
    }
    const det=a*c-b*b,dx=(c*g-b*h)/det,dy=(a*h-b*g)/det;
    let accepted=false;
    for(const scale of [1,.5,.25]){
      const X=x+scale*dx,Y=y+scale*dy,s=cost(X,Y);
      if(s<score){x=X;y=Y;score=s;accepted=true;break;}
    }
    if(!accepted||dx*dx+dy*dy<1e-8)break;
  }
  return [x,y];
}

// Input: successive No Direct packets plus AP ranges and confirmed stops.
// Output: world poses [V][2] in metres and physical EchoSpline polylines.
// O(V + ranges) extra time and memory per frame. Velocity (m/frame) is an
// exponentially filtered difference of prior estimates, reset on each stop.
export function makeApSlam(input){
  if(input.rightMethod!=='spline-slam'||input.slamVariant&&input.slamVariant!=='geometry')
    throw new RangeError('AP assistance requires No Direct geometry');
  const solver=makeGeometrySlam(input);
  let velocity;
  return {step(packet){
    const {t,slamAP}=packet,previous=solver.poses;
    if(t!==solver.t+1)throw new RangeError('Expected consecutive AP packets');
    const {held,rows}=observations(slamAP,solver.n,previous,t);
    const result=solver.step(packet,t===1?undefined:proposals=>proposals.map((q,i)=>{
      const p=previous[i];
      if(held.has(i))return p;
      if(!rows[i].length)return q;
      const gain=rows[i].length>1 ? .85 : .6;
      const centre=q.map((z,k)=>z+gain*(p[k]+velocity[i][k]-z));
      return fit(centre,rows[i],solver.sigma,solver.priorSd);
    }));
    velocity=result.estimatedPoses.map((p,i)=>t===1||held.has(i)?[0,0]:
      p.map((z,k)=>.65*(z-previous[i][k])+.35*velocity[i][k]));
    result.poseEvidence.apRanges=rows.reduce((s,r)=>s+r.length,0);
    if(result.poseEvidence.apRanges)result.poseEvidence.priorOnly=false;
    return result;
  }};
}
