import {configureKnownSpline} from './known-spline.mjs?v=20261213-consensus';
import {apLayouts} from './ap-ranges.mjs?v=20261214-ap-visibility';
import layers from './geometry-weights.mjs?v=20261213-geometry';
import {freeProtocol,makeFreeSlam} from './free-slam.mjs?v=20261214-ap-visibility&geom=2';
import {wallMatcher} from './wall-matching.mjs?v=20261213-match';
import {usesWallMatching,wallMatchingRevision,geometrySlamRevision,slamVariantName} from './right-methods.mjs?v=20261214-ap-visibility&geom=2';

function linear(x,index){
  const [w,b]=layers[index];
  return w.map((row,k)=>{
    let z=b[k];
    for(let i=0;i<row.length;i++)z+=row[i]*x[i];
    return index===5?z:z/(1+Math.exp(-z));
  });
}
const block=(x,i)=>linear(linear(x,i),i+1);
const softplus=x=>Math.max(x,0)+Math.log1p(Math.exp(-Math.abs(x)));
function pool(messages){
  const a=Array(24).fill(0);
  for(const m of messages)for(let k=0;k<a.length;k++)a[k]+=m[k];
  return a.map(v=>v/messages.length);
}

// Single snapshot, zero-based pairs with sorted echo lengths and optional direct ranges (m).
// Shared undirected features, then one message from each neighbour. No identifiers,
// timestamps, past coordinates, trajectories or ordered pair slots enter the weights.
// Output [V] of {h,scale} in m (Laplace centre and scale), null without incident echoes.
// Work O(V² w² + returns), memory O(V² w), hidden width w=24.
export function staticClearances(n,links,ranges,sigma){
  const edge=Array.from({length:n},()=>Array(n)),seen=new Set();
  for(const {i,j,dHat} of ranges)edge[i][j]=edge[j][i]={d:Math.max(.001,dHat)};
  for(const {i,j,paths} of links){
    const positive=paths.filter(p=>p.dHat>0);
    if(!positive.length)continue;
    seen.add(i);seen.add(j);
    const r=positive[0].dHat,g=(positive[1]?.dHat??r)-r;
    edge[i][j]=edge[j][i]={...edge[i][j],r,g,count:positive.length};
  }
  if(!seen.size)return Array(n).fill(null);
  for(let i=0;i<n;i++)for(let j=i+1;j<n;j++){
    const {r=0,g=0,count=0,d=0}=edge[i][j]??{};
    // For a single plane r²-d² = 4 h_i h_j. With no direct path both d and q are masked.
    const q=d?Math.sqrt(Math.max(0,r*r-d*d)):0;
    edge[i][j]=edge[j][i]=block([r/60,+!!count,Math.min(2,g/20),Math.min(6,count)/6,
      d/50,+!!d,q/60,sigma,1/n],0);
  }
  const a=edge.map(row=>pool(row.filter(Boolean)));
  return edge.map((row,i)=>{
    if(!seen.has(i))return null;
    const b=pool(row.flatMap((e,j)=>e?[block(e.concat(a[j]),2)]:[]));
    const [h,s]=block(a[i].concat(b),4);
    return {h:20*softplus(h),scale:.08+softplus(s)};
  });
}

// Closest finite patch of the previous map. For a single wall the declared
// side defines a fallback axis before the first patch is available.
function normal([x,y],walls,side){
  let best=Infinity,axis=side==='both'?null:[0,side==='lower'?-1:1];
  for(const {n,c,lo,hi} of walls){
    const h=c-x*n[0]-y*n[1],u=x*n[1]-y*n[0];
    const d=h*h+Math.max(0,lo-u,u-hi)**2;
    if(h>0&&d<best){best=d;axis=n;}
  }
  return axis;
}

// For a local fixed tangent, h=c-n·p so n·Δp = h_prev-h_now. Use a
// scalar random-walk filter for h (Laplace variance 2b²). The proposal centres
// the continuity penalty as well as seeding registration. It shares data with
// the echo residuals, so the weights do not define an independent posterior.
// Tangential motion remains ambiguous at a straight wall.
function clearanceProposal(side){
  const last=[];
  return (positions,walls,links,ranges,sigma,priorSd)=>{
    const observations=staticClearances(positions.length,links,ranges,sigma);
    let count=0;
    const poses=positions.map((p,i)=>{
      const old=last[i],obs=observations[i];
      if(!obs){last[i]=null;return p;}
      const noise=2*obs.scale**2;
      if(!old){last[i]={h:obs.h,variance:noise};return p;}
      const variance=old.variance+priorSd**2,gain=variance/(variance+noise);
      const delta=gain*(old.h-obs.h);
      last[i]={h:old.h-delta,variance:gain*noise};
      const axis=normal(p,walls,side);
      if(!axis)return p;
      count++;
      return p.map((v,k)=>v+axis[k]*delta);
    });
    return {poses,count};
  };
}

// EchoSpline sees only estimated poses and the received prefix. The same
// upper-wall fit is shared by both speeds and fleet sizes for each sensor set.
function upperFit(input){
  if((!input.apMode&&input.rightMethod!=='spline-slam')||input.wallSide!=='upper'||![3,10].includes(input.vehicles)
    ||usesWallMatching(input)||input.apMode&&apLayouts[input.apMode]?.length!==2)return null;
  return {spacing:input.apMode?2:1,support:input.apMode?2:4,bending:2,iterations:10,stride:1,consensusRadius:8};
}
export function geometryProtocol(input){
  const base=freeProtocol(input),match=usesWallMatching(input),slamVariant=match?'matching':'geometry';
  return {...base,name:slamVariantName(base.id,slamVariant),revision:match?wallMatchingRevision:geometrySlamRevision,slamVariant,
    training:'A shared range graph was trained on 29,952 static sensor layouts across 2,496 single walls on H200. No trajectories were used.',
    description:'Static wall distances guide physical range registration. Common motion along a flat wall can remain unobservable.',
    parameters:{...base.parameters,poseUpdate:'Wall clearance changes and their uncertainty set the starting point and regularization centre for range registration',
      distanceModel:'single-snapshot range graph',learnedMotion:false,
      ...(upperFit(input)?{wallFit:upperFit(input),wallReadout:'EchoSpline with robust upper ellipse tangents on the received prefix'}:{}),
      ...(match?{commonMotion:'Pair reflections registered against the last four scans using two robust rigid-transform steps',
        wallReadout:'Accumulated supported ellipse envelopes with physical EchoSpline fallback'}:{})},
    ...(match?{mapUpdateStride:1,description:'Wall tangent matching estimates a common shift and rotation from measured reflections.'}:{})};
}
export function makeGeometrySlam(input){
  const solver=makeFreeSlam(input,clearanceProposal(input.wallSide??'upper'));
  configureKnownSpline((solver.echo??solver).spline,upperFit(input),input.sigmaD);
  if(usesWallMatching(input)){
    if(input.rightMethod!=='spline-slam'||input.vehicles!==3||input.wallSide!=='upper')throw new RangeError('Unsupported wall matching receiver');
    solver.wallMatcher=wallMatcher(input.sigmaD);
  }
  return solver;
}
