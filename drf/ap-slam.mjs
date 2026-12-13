import {makeGeometrySlam} from './geometry-slam.mjs?v=20261213-adaptive&geom=2';

import {apLayouts,apPlans} from './ap-ranges.mjs?v=20261213-adaptive';

// Read the fixed site from the selected survey. Never accept coordinates on the wire.
function observations(ap,n,anchors,t,plan){
  const rows=Array.from({length:n},()=>[]),seen=new Set();
  const ranges=ap?.ranges;
  if(!Array.isArray(ranges)||t===1&&ranges.length)throw new RangeError('Invalid AP observations');
  for(const r of ranges){
    if(!Array.isArray(r)||r.length!==(plan?4:3))throw new RangeError('Invalid AP range');
    const [i,j,d,count=1]=r,k=-j-1,id=k*n+i;
    if(!Number.isInteger(i)||i<0||i>=n||!Number.isInteger(j)||k<0||k>=anchors.length||
       !Number.isFinite(d)||seen.has(id))throw new RangeError('Invalid or duplicate AP range');
    if(plan && (!Number.isInteger(count)||count<1||count>2*plan.m||
       plan.mode==='uniform'&&count!==plan.m))throw new RangeError('Invalid AP count');
    seen.add(id);
    rows[i].push([...anchors[k],Math.max(0,d),count]);
  }
  if(plan && t>1 && (rows.some(r=>r.length!==2||r[0][3]!==r[1][3])||
    plan.mode!=='target'&&rows.reduce((s,r)=>s+r[0][3],0)!==n*plan.m))throw new RangeError('Inconsistent AP budget');
  return rows;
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

// Input: successive No Direct packets and ranges to fixed APs.
// Output: world poses [V][2] in metres and physical EchoSpline polylines.
// O(V + ranges) extra time and memory per frame. Velocity (m/frame) is an
// exponentially filtered difference of prior estimates.
export function makeApSlam(input){
  if(input.rightMethod!=='spline-slam'||input.slamVariant&&input.slamVariant!=='geometry')
    throw new RangeError('AP assistance requires No Direct geometry');
  if(!Object.hasOwn(apLayouts,input.apMode))throw new RangeError('Unknown AP layout');
  const solver=makeGeometrySlam(input),anchors=apLayouts[input.apMode],plan=apPlans[input.apMode];
  let velocity;
  return {step(packet){
    const {t,slamAP}=packet,previous=solver.poses;
    if(t!==solver.t+1)throw new RangeError('Expected consecutive AP packets');
    const rows=observations(slamAP,solver.n,anchors,t,plan);
    const result=solver.step(packet,t===1?undefined:proposals=>proposals.map((q,i)=>{
      const p=previous[i];
      if(!rows[i].length)return q;
      const gain=rows[i].length>1 ? .85 : .6;
      const centre=q.map((z,k)=>z+gain*(p[k]+velocity[i][k]-z));
      // Equal independent repeats at both sites give Var(mean)=sigma²/k.
      // Only the AP residuals use that variance. Echo noise is unchanged.
      return fit(centre,rows[i],solver.sigma/Math.sqrt(rows[i][0][3]),anchors.length===2 ? .8 : solver.priorSd);
    }));
    velocity=result.estimatedPoses.map((p,i)=>t===1?[0,0]:
      p.map((z,k)=>.65*(z-previous[i][k])+.35*velocity[i][k]));
    result.poseEvidence.apRanges=rows.reduce((s,r)=>s+r.length*(r[0]?.[3]??1),0);
    if(result.poseEvidence.apRanges)result.poseEvidence.priorOnly=false;
    return result;
  }};
}
