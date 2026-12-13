import {makeGeometrySlam} from './geometry-slam.mjs?v=20261213-direct-ap&geom=2';

import {fitDistances,readRanges} from './slam-range-only.mjs?v=20261213-direct-ap&geom=2';
import weights from './direct-ap-weights.mjs';
import {usesAP} from './slam-measurements.mjs?v=20261213-direct-ap';
import {apLayouts,apPlans} from './ap-ranges.mjs?v=20261213-direct-ap';

// Read the fixed site from the selected survey. Never accept coordinates on the wire.
function observations(ap,n,anchors,surveyOnly,plan){
  const rows=Array.from({length:n},()=>[]),seen=new Set();
  const ranges=ap?.ranges;
  if(!Array.isArray(ranges)||surveyOnly&&ranges.length)throw new RangeError('Invalid AP observations');
  for(const r of ranges){
    if(!Array.isArray(r)||r.length!==(plan?4:3))throw new RangeError('Invalid AP range');
    const [i,j,d,count=1]=r,k=-j-1,id=k*n+i;
    if(!Number.isInteger(i)||i<0||i>=n||!Number.isInteger(j)||k<0||k>=anchors.length||
       !Number.isFinite(d)||seen.has(id))throw new RangeError('Invalid or duplicate AP range');
    if(plan && (!Number.isInteger(count)||count<1||count>2*plan.m||
       plan.mode==='uniform'&&count!==plan.m))throw new RangeError('Invalid AP count');
    seen.add(id);
    rows[i].push([...anchors[k],Math.max(0,d),count,k]);
  }
  if(plan && !surveyOnly && (rows.some(r=>r.length!==2||r[0][3]!==r[1][3])||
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

// Shared 5 -> 12 -> 1 static regressor. Its output scales only the continuity
// penalty, never the physical noise of an AP or a direct range.
function continuityScale(features){
  const [W,b,[v],[a]]=weights;
  let z=a;
  for(let j=0;j<b.length;j++){
    let u=b[j];
    for(let k=0;k<features.length;k++)u+=features[k]*W[j][k];
    z+=v[j]*Math.tanh(u);
  }
  return .1+3.9/(1+Math.exp(-z));
}

// [N,2] proposal, N two-site rows, zero-based edges -> [N] scales in m.
// Training uses isotropic proposal errors at independent static layouts.
function continuityScales(q,rows,links,sigma){
  const sums=q.map(()=>0),degree=q.map(()=>0);
  for(const {i,j,dHat} of links){
    const e=(Math.hypot(q[i][0]-q[j][0],q[i][1]-q[j][1])-dHat)**2;
    sums[i]+=e;sums[j]+=e;degree[i]++;degree[j]++;
  }
  return q.map(([x,y],i)=>{
    const [[a,b,d],[u,v,r]]=rows[i],l=Math.hypot(x-a,y-b),m=Math.hypot(x-u,y-v);
    const cosine=Math.abs((x-a)*(x-u)+(y-b)*(y-v))/Math.max(1e-12,l*m);
    return continuityScale([Math.log1p(6*((l-d)**2+(m-r)**2)/sigma**2),
      Math.log1p(sums[i]/Math.max(1,degree[i])/sigma**2),cosine,sigma,1/q.length]);
  });
}

// At t=1 the V1 survey fixes the side of the AP baseline via direct ranges.
// At later steps all N poses are free. Fixed endpoints occupy indices >= N.
// O(N³ + E) per joint iteration, O(N²) memory including the normal matrix.
function jointFit(prior,rows,links,sites,sigma,anchor){
  const n=rows.length,fixed=sites.slice(),edges=[];
  if(anchor)fixed.push(anchor);
  for(const edge of links){
    if(anchor&&edge.i===0)edges.push({...edge,i:edge.j,j:n+2});
    else edges.push(edge);
  }
  for(let i=anchor?1:0;i<n;i++){
    for(const [,,dHat,count,k] of rows[i])edges.push({i,j:n+k,dHat,weight:count/sigma**2});
  }
  if(anchor){
    // Obtain both intersections by reflecting the nearer AP solution about
    // the baseline. A collinear V1 cannot distinguish the two global mirrors.
    const [[x,y],[u,v]]=sites,L=Math.hypot(u-x,v-y),nx=(y-v)/L,ny=(u-x)/L;
    const seed=rows.map((obs,i)=>{
      if(i===0)return anchor.slice();
      const p=fit(anchor,obs,sigma/Math.sqrt(obs[0][3]),1e5);
      const h=2*((p[0]-x)*nx+(p[1]-y)*ny);
      const mirror=[p[0]-h*nx,p[1]-h*ny];
      const range=links.find(e=>e.i===0&&e.j===i);
      const error=q=>Math.abs(Math.hypot(q[0]-anchor[0],q[1]-anchor[1])-range.dHat);
      return range&&error(mirror)<error(p)?mirror:p;
    });
    return fitDistances(seed,edges,1e5,seed,fixed);
  }
  return fitDistances(prior,edges,continuityScales(prior,rows,links,sigma),prior,fixed);
}

// One packet -> [N,2] world estimates (m) and EchoSpline polylines. The
// velocity is a filtered difference of prior estimates in m/snapshot.
export function makeApSlam(input){
  const direct=input.rightMethod==='spline-slam-range';
  if(!usesAP(input.rightMethod,input.apMode,input.slamVariant))
    throw new RangeError('AP assistance requires No Direct geometry or Direct geometry with Uniform 24 or Timed 24');
  if(!Object.hasOwn(apLayouts,input.apMode))throw new RangeError('Unknown AP layout');
  const model=makeGeometrySlam(input),solver=direct?model.echo:model;
  const anchors=apLayouts[input.apMode],plan=apPlans[input.apMode];
  let velocity,lastMeans;
  return {step(packet){
    const {t,slamAP}=packet,previous=solver.poses;
    if(t!==solver.t+1)throw new RangeError('Expected consecutive AP packets');
    const rows=observations(slamAP,solver.n,anchors,!direct&&t===1,plan);
    // The mean sample age is 0.25 frames. Extrapolate using the two most
    // recent raw means, never an extrapolated value. The survey is at age 0.
    // Fixed range weights approximate the increased noise after extrapolation.
    let means;
    if(plan?.timed&&rows[0].length){
      means=rows.map(()=>[]);
      for(const [i,site,d] of slamAP.ranges)means[i][-site-1]=d;
      if(t>1)for(let i=0;i<rows.length;i++)for(const row of rows[i]){
        const k=row[4],d=means[i][k],age=.25;
        row[2]=Math.max(0,d+age*(d-lastMeans[i][k])/(t===2?1-age:1));
      }
    }
    const links=direct?readRanges(packet.slamDirectRanges,solver.n,input.sigmaD):[];
    if(direct){
      const anchor=packet.slamAnchorStart;
      if(packet.slamKnownStarts!==undefined || (t===1 ?
        !Array.isArray(anchor)||anchor.length!==2||!Array.from(anchor).every(Number.isFinite)
        :anchor!==undefined))throw new RangeError('Only V1 may be surveyed, at snapshot 1');
      if(t===1)packet={t,configs:packet.configs,slamKnownStarts:jointFit(null,rows,links,anchors,solver.sigma,anchor)};
    }
    const update=proposals=>{
      const centres=proposals.map((q,i)=>{
        if(!rows[i].length)return q;
        const gain=rows[i].length>1 ? .85 : .6;
        return q.map((z,k)=>z+gain*(previous[i][k]+velocity[i][k]-z));
      });
      if(direct)return jointFit(centres,rows,links,anchors,solver.sigma);
      return centres.map((q,i)=>!rows[i].length?q:
        fit(q,rows[i],solver.sigma/Math.sqrt(rows[i][0][3]),anchors.length===2 ? .8 : solver.priorSd));
    };
    const result=solver.step(packet,t===1?undefined:update,links);
    if(plan?.timed)lastMeans=means??result.estimatedPoses.map(([x,y])=>
      anchors.map(([a,b])=>Math.hypot(x-a,y-b)));
    velocity=result.estimatedPoses.map((p,i)=>t===1?[0,0]:
      p.map((z,k)=>.65*(z-previous[i][k])+.35*velocity[i][k]));
    result.poseEvidence.apRanges=rows.reduce((s,r)=>s+r.length*(r[0]?.[3]??1),0);
    if(result.poseEvidence.apRanges)result.poseEvidence.priorOnly=false;
    if(direct){
      delete result.knownStartsWorld;
      result.posePopulation='all';
      result.poseEvidence.directRangeCount=links.length;
      result.poseEvidence.observedVehicles=solver.n;
    }
    return result;
  }};
}
