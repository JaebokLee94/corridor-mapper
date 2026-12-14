import {createRng} from './rng.mjs';
import {visible} from './specular.mjs?v=20261002-model8';

// Surveyed fixed sites [K][2] in metres. Layouts stay constant throughout a run.
const vertical=[[-15,10],[-15,-30]];
const entrance=[[-5,5],[0,-40]];
// m = fleet mean number of sample pairs per vehicle and snapshot, pilots included.
export const apPlans={
  single:{mode:'uniform',m:1,positiveX:true},
  shadow:{mode:'uniform',m:1,positiveX:true,limited:true,maxRangeM:85}
};
// Older plans are retained to replay recorded measurements with their original counts.
for(const mode of ['uniform','adaptive'])for(const m of [3,6,12])apPlans[mode+2*m]={mode,m};
// Calibrated on static survey points, 0.4 m range noise. No drive data.
apPlans.target12={mode:'target',m:6,threshold:.16580882602857708};
apPlans.timed24={mode:'uniform',m:12,timed:true};
apPlans.shadow24={mode:'uniform',m:12,limited:true,maxRangeM:85};
export const apLayouts={
  fixed1:[[0,-40]],
  fixed2:[[0,-40],[100,-40]],
  compact2:[[0,-20],[0,0]],
  entry2:entrance,
  ...Object.fromEntries(Object.entries(apPlans).map(([key,plan])=>[key,plan.positiveX?vertical:entrance])),
  entry4:[[-10,5],[-5,-40],[0,-40],[0,5]],
  entry6:[[-10,-40],[-10,0],[-10,5],[-5,-40],[-5,5],[0,-40]],
  entry12:[[-10,-40],[-10,0],[-10,5],[-5,-40],[-5,-35],[-5,0],[-5,5],[0,-40],[0,-35],[0,-30],[0,0],[0,5]],
  site2:[[5,-40],[90,-40]],
  site4:[[0,5],[20,-40],[85,-40],[100,5]],
  site6:[[0,-40],[20,-40],[40,-40],[60,-40],[80,-40],[100,-40]],
  site12:[[0,-40],[10,-40],[20,-40],[25,-40],[35,-40],[45,-40],[55,-40],[65,-40],[75,-40],[80,-40],[90,-40],[100,-40]]
};

// Shared URLs configure a new acquisition. Raw recordings keep their original protocol.
export function liveAPMode(mode){
  if(typeof mode!=='string')return mode;
  if(mode==='entry2')return 'single';
  const plan=apPlans[mode];
  return plan?.m>1 ? plan.limited?'shadow':'single' : mode;
}

export function apLabel(mode){
  if(mode==='single')return '2 APs';
  const plan=apPlans[mode];
  if(plan?.timed)return '2 APs · Timed 24';
  if(plan?.limited)return `2 APs · ${plan.maxRangeM} m + LOS`;
  if(plan?.mode==='target')return '2 APs · Target 0.41 m';
  if(plan)return '2 APs · '+(plan.mode==='uniform'?'Uniform ':'Adaptive ')+(2*plan.m);
  if(mode==='fixed1')return '1 fixed AP';
  if(mode==='fixed2')return '2 fixed APs';
  if(mode==='compact2')return 'Narrow entrance · 2 APs';
  const count=apLayouts[mode].length;
  return (mode.startsWith('entry')?'Entrance':'Distributed')+' · '+count+' APs';
}

// Equal count at both APs minimizes the two-link covariance trace at fixed
// total count. The angle between the unit range gradients comes from the
// two noisy pilot ranges, invariant to the unknown side of the AP baseline.
// Input: two length-N vectors (m). Output: N integers, pilots included.
export function allocatePairs(first,second,baselineSq,sigma,{mode,m,threshold}){
  const n=first.length;
  if(mode==='uniform')return Array(n).fill(m);
  const v=Math.max(.05,sigma)**2,w=v/1.5**2;
  const cosine=first.map((a,i)=>{
    const b=second[i];
    return a>0 && b>0 ? Math.min(1,Math.abs((a*a+b*b-baselineSq)/(2*a*b))) : 1;
  });
  // Local trace (m²) for k independent measurements per AP with 1.5 m
  // isotropic continuity prior. It does not resolve the mirror ambiguity.
  const variance=(i,k)=>v/(w+k*(1+cosine[i]))+v/(w+k*(1-cosine[i]));
  const counts=Array(n).fill(1),cap=2*m;
  if(mode==='target'){
    // O(m N), stop each car separately at the local target or the cap.
    for(let i=0;i<n;i++)while(counts[i]<cap && variance(i,counts[i])>threshold)counts[i]++;
    return counts;
  }
  // Minimize the worst local trace with exactly m*N pairs. For decreasing
  // variance curves each increment must remove a current maximum. A cap of
  // 2*m protects the others even when the two directions are nearly collinear.
  // Work O(m N²) for 3 or 10 vehicles, O(N) memory.
  const gains=counts.map((k,i)=>variance(i,k));
  for(let j=n;j<m*n;j++){
    let i=0;
    for(let l=1;l<n;l++)if(gains[l]>gains[i])i=l;
    const k=++counts[i];
    gains[i]=k<cap?variance(i,k):-Infinity;
  }
  return counts;
}

// Draw the two pilots from the same slots as the original entry survey.
// Only acquire requested repeats. Each pair adds one sample per AP.
// Wire row [car, negative AP id, mean range in m, count]. Timed 24 samples
// the interpolated sensor pose at ages 0.40 to 0.10 snapshot, except at t=1.
// Limited plans test the true segment against S cubic spans in O(N S).
// Only received means reach the receiver. No visibility or loss reason is sent.
function measureRepeated(anchors,poses,t,seed,sigma,plan,previousPoses,spans){
  const n=poses.length,[[x,y],[u,v]]=anchors;
  const timed=plan.timed && t>1;
  if(plan.limited&&!Array.isArray(spans))throw new RangeError('AP visibility requires wall spans');
  if(timed && (!Array.isArray(previousPoses) || poses.some((_,i)=>{
    const p=previousPoses[i];
    return !Array.isArray(p)||p.length!==2||!Number.isFinite(p[0])||!Number.isFinite(p[1]);
  })))throw new RangeError('Timed APs require previous sensor positions');
  const distances=timed?null:anchors.map(([a,b])=>poses.map(([px,py])=>Math.hypot(px-a,py-b)));
  const read=(k,i,j)=>{
    const noise=sigma*createRng(seed,'ap',i,t,2*j+k).normal();
    if(!timed)return distances[k][i]+noise;
    const [a,b]=anchors[k],[px,py]=previousPoses[i],[qx,qy]=poses[i],age=.10+.30*(11-j)/11;
    return Math.hypot(px+(qx-px)*(1-age)-a,py+(qy-py)*(1-age)-b)+noise;
  };
  const pilot=anchors.map((site,k)=>poses.map((p,i)=>{
    if(plan.limited && (distances[k][i]>plan.maxRangeM||!visible(spans,site,p)))return null;
    return read(k,i,0);
  }));
  const counts=allocatePairs(pilot[0],pilot[1],(u-x)**2+(v-y)**2,sigma,plan);
  const ranges=[];
  for(let k=0;k<2;k++)for(let i=0;i<n;i++){
    if(pilot[k][i]===null)continue;
    const count=counts[i];
    let sum=pilot[k][i];
    for(let j=1;j<count;j++)sum+=read(k,i,j);
    ranges.push([i,-k-1,sum/count,count]);
  }
  return {ranges};
}

// Only Direct needs AP ranges during the initial survey, when just V1 is known.
// The same noise draw follows each AP slot across layouts. IDs -1 through -K identify sites.
// No AP echoes or transmitted vehicle coordinates. O(N K) time and storage.
export function measureAP(anchors,poses,t,seed,sigmaD,plan,includeFirst=false,previousPoses,spans){
  if(t===1&&!includeFirst)return {ranges:[]};
  if(plan)return measureRepeated(anchors,poses,t,seed,sigmaD,plan,previousPoses,spans);
  const ranges=[];
  for(const [k,[a,b]] of anchors.entries()){
    for(const [i,[x,y]] of poses.entries()){
      const noise=createRng(seed,'ap',i,t,k).normal();
      ranges.push([i,-1-k,Math.hypot(x-a,y-b)+sigmaD*noise]);
    }
  }
  return {ranges};
}
