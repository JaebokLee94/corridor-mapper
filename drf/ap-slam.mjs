import {makeGeometrySlam} from './geometry-slam.mjs?v=20261214-drive&geom=2&spans=1';
import {estimateSlamWall} from './slam-wall-continuity.mjs?v=20261214-spans';

import {fitDistances,readRanges} from './slam-range-only.mjs?v=20261214-drive&geom=2&spans=1';
import {associations,readEchoLinks} from './slam-echo-only.mjs?v=20261214-drive&geom=2&spans=1';
import {solve} from './pspt-math.mjs';
import archivedWeights from './direct-ap-weights.mjs';
import singleWeights from './direct-ap-single-weights.mjs?v=20261214-drive';
import {usesAP} from './slam-measurements.mjs?v=20261214-drive';
import {apLayouts,apPlans} from './ap-ranges.mjs?v=20261214-drive';

// Read the fixed site from the selected survey. Never accept coordinates on the wire.
function observations(ap,n,anchors,surveyOnly,plan,initial){
  const rows=Array.from({length:n},()=>[]),seen=new Set();
  const ranges=ap?.ranges;
  if(!Array.isArray(ranges)||surveyOnly&&ranges.length)throw new RangeError('Invalid AP observations');
  for(const r of ranges){
    if(!Array.isArray(r)||r.length!==(plan?4:3))throw new RangeError('Invalid AP range');
    const [i,j,d]=r,count=plan?r[3]:1,k=-j-1,id=k*n+i;
    if(!Number.isInteger(i)||i<0||i>=n||!Number.isInteger(j)||k<0||k>=anchors.length||
       !Number.isFinite(d)||seen.has(id))throw new RangeError('Invalid or duplicate AP range');
    if(plan && (!Number.isInteger(count)||count<1||count>2*plan.m||
       plan.mode==='uniform'&&count!==plan.m))throw new RangeError('Invalid AP count');
    seen.add(id);
    rows[i].push([...anchors[k],Math.max(0,d),count,k]);
  }
  if(plan && (!plan.limited||initial) && !surveyOnly && (rows.some(r=>r.length!==2||r[0][3]!==r[1][3])||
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
function continuityScale(features,weights){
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
    // The trained scale expects a complete AP pair. Keep the nominal prior on incomplete rows.
    if(rows[i].length<2)return .8;
    const [[a,b,d],[u,v,r]]=rows[i],l=Math.hypot(x-a,y-b),m=Math.hypot(x-u,y-v);
    const cosine=Math.abs((x-a)*(x-u)+(y-b)*(y-v))/Math.max(1e-12,l*m);
    // Mean squared AP innovation in units of the link variance sigma²/count.
    const count=rows[i][0][3];
    return continuityScale([Math.log1p((count/2)*((l-d)**2+(m-r)**2)/sigma**2),
      Math.log1p(sums[i]/Math.max(1,degree[i])/sigma**2),cosine,sigma,1/q.length],
      count===1?singleWeights:archivedWeights);
  });
}

// A rigid rotation about the AP midpoint preserves every inter-vehicle range.
// Fit a single angle with a continuity penalty. Complete, single-shot rows
// have equal variance. O(N) time and storage per iteration, metres and radians.
function alignAP(points,rows,sites,sigma,scales){
  const x0=sites[0][0],y0=(sites[0][1]+sites[1][1])/2;
  const loss=p=>p.reduce((sum,[x,y],i)=>sum+rows[i].reduce(
    (cost,[a,b,d])=>cost+(Math.hypot(x-a,y-b)-d)**2,0),0);
  // A turn theta displaces car i by ~r_i*theta. Average the standardized
  // penalties since all cars share the turn and are not independent priors.
  const precision=points.reduce((sum,[x,y],i)=>
    sum+((x-x0)**2+(y-y0)**2)*((sigma/scales[i])**2/points.length),0);
  let p=points,theta=0,penalty=0;
  for(let step=0;step<4;step++){
    let h=0,g=0;
    for(const [i,[x,y]] of p.entries())for(const [a,b,d] of rows[i]){
      const r=Math.hypot(x-a,y-b);
      if(!r)continue;
      const j=(x-x0)*(y0-b)/r;
      h+=j*j;g+=j*(d-r);
    }
    if(h===0)break;
    // The linearized AP loss drops by g²/h at the best turn. Use its
    // Gaussian likelihood ratio to relax the penalty on well-supported turns.
    if(!step)penalty=precision*Math.exp(-.5*g*g/(sigma*sigma*h));
    g-=penalty*theta;h+=penalty;
    if(Math.abs(g/h)<1e-6)break;
    const c=Math.cos(g/h),s=Math.sin(g/h);
    const next=p.map(([x,y])=>[x0+c*(x-x0)-s*(y-y0),y0+s*(x-x0)+c*(y-y0)]);
    if(next.some(([x])=>x<x0))break;
    p=next;theta+=g/h;
  }
  return p!==points && loss(p)<loss(points)?p:points;
}

// O(N+E) to score the current [N,2] fit, in units of range-noise variance.
// A high residual can indicate a reflected formation trapped by continuity.
// Seed a second range solve from the AP circles with a nearly flat prior.
// A retry costs at most six more joint steps, O(N³+E) each, O(N²) space.
function recoverAP(local,rows,sites,edges,sigma,minX){
  const loss=p=>{
    const q=p.concat(sites);
    let cost=0;
    for(const {i,j,dHat,weight} of edges)
      cost+=weight*(Math.hypot(q[i][0]-q[j][0],q[i][1]-q[j][1])-dHat)**2;
    return cost;
  };
  const cost=loss(local);
  // Trigger at twice the nominal noise energy, not a calibrated chi-square test.
  if(cost<=2*edges.length)return local;
  const start=rows.map((row,i)=>{
    const [x,y]=fit(local[i],row,sigma,1e5);
    return [minX+Math.abs(x-minX),y];
  });
  const other=fitDistances(start,edges,1e5,start,sites,minX);
  return loss(other)<cost?other:local;
}

// The vertical survey supplies x >= minX in metres, without a velocity constraint.
// Older layouts use direct ranges to the surveyed V1 to select the initial mirror.
// At later steps all N poses are free. Fixed endpoints occupy indices >= N.
// O(N³ + E) per joint iteration, O(N²) memory including the normal matrix.
function jointFit(prior,rows,links,sites,sigma,minX,anchor,reflections){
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
      if(Number.isFinite(minX))return [minX+Math.abs(p[0]-minX),p[1]];
      const h=2*((p[0]-x)*nx+(p[1]-y)*ny);
      const mirror=[p[0]-h*nx,p[1]-h*ny];
      const range=links.find(e=>e.i===0&&e.j===i);
      const error=q=>Math.abs(Math.hypot(q[0]-anchor[0],q[1]-anchor[1])-range.dHat);
      return range&&error(mirror)<error(p)?mirror:p;
    });
    return fitDistances(seed,edges,1e5,seed,fixed,minX);
  }
  if(Number.isFinite(minX))prior=prior.map(([x,y])=>[Math.max(minX,x),y]);
  const scale=continuityScales(prior,rows,links,sigma);
  const complete=Number.isFinite(minX)&&rows.every(r=>r.length===2);
  // Add a one-reading noise floor to limit overconfident continuity at crossings.
  if(complete)for(let i=0;i<n;i++)scale[i]=Math.hypot(scale[i],sigma);
  // On the AP line every x derivative can vanish, even after the fleet moves.
  // Restart from the two measured circles in that case, retaining the same loss.
  const onLine=prior.every(([x])=>x===minX);
  const start=onLine?prior.map((p,i)=>{
    if(rows[i].length!==2)return p;
    const [x,y]=fit(p,rows[i],sigma,1e5);
    return [minX+Math.abs(x-minX),y];
  }):prior;
  const seed=fitDistances(prior,edges,scale,start,fixed,minX);
  if(complete){
    const local=alignAP(seed,rows,sites,sigma,scale);
    return recoverAP(local,rows,sites,edges,sigma,minX);
  }
  if(!reflections)return seed;
  return refineWithEchoes(seed,prior,scale,edges,sites,reflections,sigma,rows,minX);
}

// Refine [N,2] positions in m using the previous estimated wall. Each step
// rebuilds the robust echo associations. Only echoes touching a missing AP
// link are added. The centre penalties are regularizers, not independent
// measurements. O(N³ + E + association cost) per step, O(N²) normal matrix.
function refineWithEchoes(seed,prior,scale,edges,sites,{echoes,walls},sigma,rows,minX){
  const n=prior.length;
  let p=seed;
  for(let step=0;step<3;step++){
    const q=p.concat(sites);
    const H=Array.from({length:2*n},(_,i)=>Array.from({length:2*n},(_,j)=>i===j?1/scale[i>>1]**2:0));
    const b=p.flatMap((v,i)=>v.map((x,k)=>(prior[i][k]-x)/scale[i]**2));
    function add(i,j,ga,gb,e,w){
      const ids=[2*i,2*i+1,2*j,2*j+1],g=[...ga,...gb],m=j>=n?2:4;
      for(let k=0;k<m;k++){
        b[ids[k]]-=w*g[k]*e;
        for(let l=0;l<m;l++)H[ids[k]][ids[l]]+=w*g[k]*g[l];
      }
    }
    for(const {i,j,dHat,weight} of edges){
      const x=q[i][0]-q[j][0],y=q[i][1]-q[j][1],r=Math.max(1e-9,Math.hypot(x,y));
      add(i,j,[x/r,y/r],[-x/r,-y/r],r-dHat,weight);
    }
    for(const {i,j,hit,e} of associations(p,echoes,walls,sigma,.8)){
      if(rows[i].length===2&&rows[j].length===2)continue;
      // Cauchy weight with extra variance for the fitted reflector.
      const v=sigma*sigma*2;
      add(i,j,hit.ga,hit.gb,e,1/(v+e*e));
    }
    const d=solve(H,b);
    p=p.map(([x,y],i)=>[Math.max(minX,x+d[2*i]),y+d[2*i+1]]);
    if(Math.max(...d.map(Math.abs))<1e-4)break;
  }
  return p;
}

// One packet -> [N,2] world estimates (m) and EchoSpline polylines. The
// velocity is a filtered difference of prior estimates in m/snapshot.
export function makeApSlam(input){
  const direct=input.rightMethod==='spline-slam-range';
  if(!usesAP(input.rightMethod,input.apMode,input.slamVariant))
    throw new RangeError('AP assistance requires Geometry only with a supported AP layout');
  if(!Object.hasOwn(apLayouts,input.apMode))throw new RangeError('Unknown AP layout');
  const model=makeGeometrySlam(input),solver=direct?model.echo:model;
  const anchors=apLayouts[input.apMode],plan=apPlans[input.apMode];
  const minX=plan?.positiveX?anchors[0][0]:-Infinity;
  // In 2D, at least three incident pair ranges give one redundant constraint
  // per car. Count the actual links before using this extra pose refinement.
  const sparseMap=plan?.limited&&(!direct||solver.n<=3);
  const gap=Array(solver.n).fill(0);
  const report=sparseMap?makeGeometrySlam({...input,rightMethod:'spline-slam'}).spline:null;
  let velocity,lastMeans,filtered=false,wall,dirty=false;
  // Retain the full working map for tracking. A second prefix uses only
  // pairs within a three-snapshot grace period of two-site support.
  function collect({t,configs}){
    const kept=configs.filter(({i,j})=>gap[i-1]<=3&&gap[j-1]<=3);
    if(kept.length!==configs.length)filtered=true;
    if(kept.length){report.observe({t,configs:kept});dirty=true;}
  }
  return {step(packet){
    const {t,slamAP}=packet,previous=solver.poses;
    if(t!==solver.t+1)throw new RangeError('Expected consecutive AP packets');
    const rows=observations(slamAP,solver.n,anchors,!direct&&t===1,plan,t===1);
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
      if(t===1)packet={t,configs:packet.configs,slamKnownStarts:jointFit(null,rows,links,anchors,solver.sigma,minX,anchor)};
    }
    const update=proposals=>{
      const degree=Array(solver.n).fill(0);
      for(const {i,j} of links){degree[i]++;degree[j]++;}
      const joint=plan?.limited&&rows.some(r=>!r.length)&&degree.every(v=>v>=3);
      const centres=proposals.map((q,i)=>{
        if(plan?.limited)gap[i]=rows[i].length===2?0:gap[i]+1;
        if(!rows[i].length&&!plan?.limited)return q;
        const gain=rows[i].length>1 ? .85 : joint ? 1 : rows[i].length ? .6 : .5;
        return q.map((z,k)=>z+gain*(previous[i][k]+velocity[i][k]-z));
      });
      if(direct)return jointFit(centres,rows,links,anchors,solver.sigma,minX,null,
        joint?{echoes:readEchoLinks(packet.configs,solver.n),walls:solver.walls}:null);
      return centres.map((q,i)=>!rows[i].length?q:
        fit(q,rows[i],solver.sigma/Math.sqrt(rows[i][0][3]),anchors.length===2 ? .8 : solver.priorSd));
    };
    const result=solver.step(packet,t===1?undefined:update,links,report?collect:null);
    if(filtered&&dirty&&result.mapUpdated){
      const next=estimateSlamWall(report,input.sigmaD).wall;
      if(next.curves.some(c=>c.length>1))wall=next;
      dirty=false;
    }
    if(wall){
      delete result.supportedCurves;
      delete result.interpolatedCurves;
      Object.assign(result,wall);
    }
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
