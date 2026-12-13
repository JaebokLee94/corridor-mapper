/** EchoSpline (method 5). Fit a single-valued wall to measured bistatic ranges.
 * Inputs: successive measured snapshots (pair IDs, two positions [m], ranges [m]).
 * Output: separate polylines in metres, within one measured horizontal observation interval of contact support by default.
 * No labels, future snapshots, field pixels or trained weights enter the fit.
 * For M nonempty pair/snapshots, N horizontal samples and K spline coefficients,
 * each fit iteration scans O(MN) distances, plus echo assignment and a banded solve.
 * For a monotone T-row track with K observations per spatial window, local fits
 * cost O(TK), or O(T²) for reversing tracks. Both wall sides reuse each pair of contacts.
 */
import { commonTangents } from './common-tangent.mjs?v=20261208-upper-map-speed';
import { extendTrajectoryDomain } from './trajectory-domain.mjs';
import { exactMedian } from './order-statistic.mjs';
import {spatialInitializer,previousSpatialInitializer,isSpatialInitializer,physicalDesign,forecastRange,localLine,midpoint,movement,
  weightSpread,cutoffFromSpread,trackNoise,missedCost,matchBudget,confidenceGap} from './echospline-spatial.mjs?v=20261213-consensus';
import {partialRanges,rangeOrder} from './partial-range-assignment.mjs?v=20261213-cache';
import { minimumAssignment } from './range-assignment.mjs';
const clip=(x,a,b)=>Math.min(b,Math.max(a,x));
const zeros=n=>new Float64Array(n);

// Minimum absolute-distance assignment in 1D: an optimal pairing preserves sorted
// order. Match every element of the smaller list to a subsequence of the larger.
function match(a,b) {
  if(!a.length||!b.length)return [];
  if(a.length>b.length)return match(b,a).map(([j,i])=>[i,j]);
  const ai=a.map((_,i)=>i).sort((i,j)=>a[i]-a[j]),bi=b.map((_,i)=>i).sort((i,j)=>b[i]-b[j]);
  if(a.length===b.length)return ai.map((i,k)=>[i,bi[k]]);
  const n=b.length+1, chosen=new Uint8Array((a.length+1)*n);let prev=zeros(n);
  for(let i=1;i<=a.length;i++){
    const curr=zeros(n);curr.fill(Infinity);
    for(let j=i;j<n;j++){
      const take=prev[j-1]+Math.abs(a[ai[i-1]]-b[bi[j-1]]);
      if(take<=curr[j-1]){curr[j]=take;chosen[i*n+j]=1;}else curr[j]=curr[j-1];
    }prev=curr;
  }
  const out=[];for(let i=a.length,j=b.length;i;j--){if(chosen[i*n+j])out.push([ai[--i],bi[j-1]]);}
  return out;
}

// Cholesky solve for a positive definite matrix in lower-band storage.
// Return null if the factorization or solution is not finite and usable.
function solve(mat,rhs,n,bw=4){
  const l=mat.slice(),x=rhs.slice();
  for(let i=0;i<n;i++)for(let j=Math.max(0,i-bw+1);j<=i;j++){
    let s=l[i*bw+i-j];
    for(let k=Math.max(0,i-bw+1);k<j;k++)s-=l[i*bw+i-k]*l[j*bw+j-k];
    if(i===j && (!(s>0) || !Number.isFinite(s)))return null;
    l[i*bw+i-j]=i===j?Math.sqrt(s):s/l[j*bw];
  }
  for(let i=0;i<n;i++){for(let k=1;k<bw&&k<=i;k++)x[i]-=l[i*bw+k]*x[i-k];x[i]/=l[i*bw];}
  for(let i=n-1;i>=0;i--){for(let k=1;k<bw&&i+k<n;k++)x[i]-=l[(i+k)*bw+k]*x[i+k];x[i]/=l[i*bw];}
  return x.every(Number.isFinite)?x:null;
}
function outer(h,idx,w,scale){
  for(let i=0;i<w.length;i++)for(let j=0;j<=i;j++)h[(idx+i)*4+i-j]+=scale*w[i]*w[j];
}
function mul(h,x){
  const y=zeros(x.length);
  for(let i=0;i<x.length;i++){
    y[i]+=h[i*4]*x[i];
    for(let d=1;d<4&&d<=i;d++){const k=h[i*4+d];y[i]+=k*x[i-d];y[i-d]+=k*x[i];}
  }return y;
}
function basis(u,knots,n,spacing,out={idx:0,w:[1,0,0,0]},left=[],right=[]){
  let span=Math.min(n-1,3+Math.floor((u-knots[0])/spacing));span=Math.max(3,span);
  const w=out.w;w[0]=1;
  for(let j=1;j<=3;j++){
    left[j]=u-knots[span+1-j];right[j]=knots[span+j]-u;let saved=0;
    for(let r=0;r<j;r++){const v=w[r]/(right[r+1]+left[j-r]);w[r]=saved+right[r+1]*v;saved=left[j-r]*v;}
    w[j]=saved;
  }out.idx=span-3;return out;
}
const value=(c,{idx,w})=>0+w[0]*c[idx]+w[1]*c[idx+1]+w[2]*c[idx+2]+w[3]*c[idx+3];
const sgCache=new Map();
function smoothed(track,k,window=9){
  const n=track.length,w=Math.min(window,n%2?n:n-1),start=clip(k-(w>>1),0,n-w),at=k-start,key=w*10+at;
  let weights=sgCache.get(key);
  if(!weights){
    const h=zeros(9);
    for(let i=0;i<w;i++){const t=i-at,a=[1,t,t*t];for(let j=0;j<3;j++)for(let l=0;l<=j;l++)h[j*3+j-l]+=a[j]*a[l];}
    weights=[[1,0,0],[0,1,0]].map(rhs=>{
      const c=solve(h,rhs,3,3);
      if(!c)throw new Error('Invalid fixed quadratic regression stencil');
      return Array.from({length:w},(_,i)=>c[0]+(i-at)*(c[1]+(i-at)*c[2]));
    });
    sgCache.set(key,weights);
  }
  return weights.map(row=>row.reduce((sum,w,i)=>sum+w*track[start+i].r,0));
}
// Evaluate the least-squares line in frame time at track[k]. At either end,
// shift the entire odd window inside the received prefix (at most seven samples).
function linearLength(track,k) {
  const width=Math.min(7,track.length%2?track.length:track.length-1);
  const center=(width-1)/2,start=clip(k-center,0,track.length-width);
  let sum=0,moment=0;
  for(let i=0;i<width;i++){
    const r=track[start+i].r;
    sum+=r;moment+=(i-center)*r;
  }
  return sum/width+(k-start-center)*moment/(width*(width*width-1)/12);
}

function adjacentTangents(track,j,r=linearLength(track,j-1),s=linearLength(track,j)) {
  const a=track[j-1].p,b=track[j].p;
  const distance=(p,q)=>Math.hypot(p[0]-q[0],p[1]-q[1]);
  const admissible=(p,v)=>v>0 && v*v-(p.b[0]-p.a[0])**2-(p.b[1]-p.a[1])**2>.01;
  if(!admissible(a,r) || !admissible(b,s) ||
     !(Math.abs(s-r)<.975*(distance(a.a,b.a)+distance(a.b,b.b))))return [];
  return commonTangents(a,r,b,s);
}

// Tracks are append-only. Only windows reached by new midpoints can change.
// Keep two scalars per pair instead of O(T²) regression weights on reversing tracks.
function refreshSpatialTangents(track){
  const first=track.spatialCount??0;
  if(first===track.length)return;
  // Include every arrival since the last fit, even across reversals and skipped fits.
  let lo=Infinity,hi=-Infinity;
  for(let i=first;i<track.length;i++){
    const x=midpoint(track[i].p);
    lo=Math.min(lo,x);hi=Math.max(hi,x);
  }
  const radius=physicalDesign.width/2;
  let dirty=false,line;
  for(let j=0;j<track.length;j++){
    const row=track[j],x=midpoint(row.p),prevDirty=dirty;
    dirty=lo-x<radius && x-hi<radius;
    if(!j || !(dirty||prevDirty) || row.p.t!==track[j-1].p.t+1){
      line=undefined;
      continue;
    }
    const a=line===undefined?localLine(track,j-1):line;
    line=localLine(track,j);
    if(!a || !line){row.spatialTangents=null;continue;}
    const old=row.spatialTangents,r=a.value,s=line.value;
    const roots=old && old.r===r && old.s===s ? old.roots : adjacentTangents(track,j,r,s);
    row.spatialTangents={r,s,roots,spread:roots.length?weightSpread(a,line):0,
      distance:roots.length?movement(track[j-1].p,row.p):0};
  }
  track.spatialCount=track.length;
}

// Keep candidates from both endpoints inside the measured trajectory domain.
// Adjacent accepted pairs share a frame: keep its contact from the first pair.
// A new frame can change endpoint smoothing, or expand bounds for older roots.
function tangentSupports(tracks,signs,limits,sides,sigmaRange) {
  const spatial=sigmaRange!==undefined;
  const valid=(point,p,sign)=>point[0]>=limits[0] && point[0]<=limits[1] &&
    sign*point[1]>=Math.max(sign*p.a[1],sign*p.b[1])-.4;
  for(const track of tracks){
    if(track.length<(spatial?2:5))continue;
    if(spatial)refreshSpatialTangents(track);
    const lastAccepted=signs.map(()=>-1);
    for(let j=1;j<track.length;j++){
      const row=track[j],prev=track[j-1];
      let roots=row.tangents,cutoff=.3;
      if(spatial){
        const pair=row.spatialTangents;
        if(!pair?.roots.length)continue;
        roots=pair.roots;
        // Noise and the observable domain may change even on a closed track.
        cutoff=cutoffFromSpread(pair.spread,sigmaRange,pair.distance);
      }else if(!roots){
        roots=adjacentTangents(track,j);
        if(track.closed || (track.length>=7 && j+3<track.length))row.tangents=roots;
      }
      for(let h=0;h<signs.length;h++){
        const sign=signs[h],includePrevious=lastAccepted[h]!==j-1;
        for(const line of roots){
          if(!(sign*line.normal[1]>cutoff) || !valid(line.previous,prev.p,sign) || !valid(line.current,row.p,sign))continue;
          if(includePrevious)sides[h].push([...line.previous,line.slope]);
          sides[h].push([...line.current,line.slope]);
          lastAccepted[h]=j;
        }
      }
    }
  }
}
// Upper-wall initialization on the received prefix. For a trial tangent y=s*x+h,
// n=(-s,1), D=b-a and v=d²-|D|², the ellipse supports h=n·mid+(v|n|²+(n·D)²)^.5/2.
// Its contact has x=-dh/ds. Score each direction by robust intercept agreement
// across nearby frames on that link. Curvature allows O(dx²) intercept error.
// E measured echoes, K returns in a link window, A=81 slopes: O(AEK) time,
// O(E) temporary storage. Output [x (m), y (m), dy/dx] for the existing spline.
function upperContacts(pairs,[lo,hi],radius,cache){
  const points=[];
  for(const {frames} of pairs.values()){
    const rows=[],pending=[];
    const closedThrough=frames.at(-1).t-radius;
    for(const {a,b,rs,t} of frames){
      const dx=b[0]-a[0],dy=b[1]-a[1];
      const settled=cache?.get(rs);
      for(let j=0;j<rs.length;j++){
        const d=rs[j];
        const v=d*d-dx*dx-dy*dy;
        if(!(d>0 && v>.01))continue;
        const row={t,dx,dy,v,x:(a[0]+b[0])/2,y:(a[1]+b[1])/2,
          top:Math.max(a[1],b[1]),best:2.5,hit:settled?.[j],rs,j};
        rows.push(row);
        if(row.hit===undefined)pending.push(row);
      }
    }
    let first=0,end=0;
    for(const p of pending){
      while(rows[first].t<p.t-radius)first++;
      while(end<rows.length && rows[end].t<=p.t+radius)end++;
      p.first=first;p.end=end;
    }
    const start=pending[0]?.first??rows.length;
    for(let i=-40;i<=40 && pending.length;i++){
      const slope=.025*i;
      for(let j=start;j<rows.length;j++){
        const p=rows[j];
        const dot=p.dy-slope*p.dx,r=Math.sqrt(p.v*(1+slope*slope)+dot*dot);
        p.h=p.y-slope*p.x+r/2;
        p.cx=p.x+(p.dx*dot-p.v*slope)/(2*r);
      }
      for(const p of pending){
        const cy=p.h+slope*p.cx;
        if(cy<p.top-.2 || p.cx<lo || p.cx>hi)continue;
        let mass=0,shift=0;
        for(let k=p.first;k<p.end;k++){
          const q=rows[k];
          if(p.t===q.t && p!==q)continue;
          const dh=q.h-p.h,dx=q.cx-p.cx;
          const w=1/(1+dh*dh/(.11+.001*dx*dx*dx*dx))/(1+.01*dx*dx);
          mass+=w;shift+=w*dh;
        }
        const score=mass-1.5*slope*slope;
        if(score>p.best){p.best=score;p.hit=[p.cx,cy+shift/mass,slope];}
      }
    }
    // A contact is final only when the entire time window has arrived and
    // the ellipse (semi-major axis d/2) already fits inside the expanding x domain.
    if(cache)for(const p of pending){
      const r=p.rs[p.j]/2;
      if(p.t>closedThrough || p.x-r<=lo || p.x+r>=hi)continue;
      if(!cache.has(p.rs))cache.set(p.rs,[]);
      cache.get(p.rs)[p.j]=p.hit??null;
    }
    for(const p of rows)if(p.hit)points.push(cache?p.hit.slice():p.hit);
  }
  return points;
}

function inversePoint(p,r,rate,sign,straight,referenceFit,minCos=.3,maxRate=.975){
  const {a,b,va,vb}=p,bx=b[0]-a[0],by=sign*(b[1]-a[1]),s=r*r-bx*bx-by*by;
  if(!(s>.01&&r>0&&Math.abs(rate)<maxRate*(Math.hypot(...va)+Math.hypot(...vb))))return [];
  const midX=(a[0]+b[0])/2,midY=sign*(a[1]+b[1])/2;
  function sample(t,point=false){
    const sn=Math.sin(t),cs=Math.cos(t),bn=bx*sn+by*cs,root=Math.sqrt(s+bn*bn);
    if(straight&&!point)return 2*sn*root+r*rate;
    const x=midX+(s*sn+bx*bn)/(2*root),y=midY+(s*cs+by*bn)/(2*root);
    if(point)return (cs>minCos&&y>=Math.max(sign*a[1],sign*b[1])-.4)?[x,sign*y,-sign*sn/cs]:null;
    const dx=x-a[0],dy=y-sign*a[1],ex=x-b[0],ey=y-sign*b[1];
    return -(dx*va[0]+dy*sign*va[1])/Math.max(1e-12,Math.hypot(dx,dy))-(ex*vb[0]+ey*sign*vb[1])/Math.max(1e-12,Math.hypot(ex,ey))-rate;
  }
  const edge=Math.PI/2-.001,steps=straight?1:63,roots=[];let lo=-edge,fl=sample(lo);
  for(let j=1;j<=steps;j++){
    const hi=-edge+2*edge*j/steps,fh=sample(hi);
    if((fl<=0&&fh>=0)||(fl>=0&&fh<=0)){
      let a0=lo,b0=hi,lastMid=lo;
      for(let k=0;k<(straight?18:30);k++){const m=(a0+b0)/2;lastMid=m;if((sample(m)<0)===(fl<0))a0=m;else b0=m;}
      const p=sample(referenceFit && straight?lastMid:(a0+b0)/2,true);if(p)roots.push(p);
    }lo=hi;fl=fh;
  }return roots;
}
function initialise(points,x){
  const p=points.sort((a,b)=>a[0]-b[0]),near=zeros(x.length),y=zeros(x.length);
  let lo=0,hi=0,closest=0;
  for(let j=0;j<x.length;j++){
    const q=x[j];while(lo<p.length&&p[lo][0]<q-3)lo++;while(hi<p.length&&p[hi][0]<=q+3)hi++;
    while(closest+1<p.length&&Math.abs(p[closest+1][0]-q)<Math.abs(p[closest][0]-q))closest++;
    near[j]=Math.abs(q-p[closest][0]);
    if(hi-lo>=2){
      const projected=new Float64Array(hi-lo);
      for(let i=lo;i<hi;i++){const [px,py,s]=p[i];projected[i-lo]=py+(q-px)*s;}
      y[j]=exactMedian(projected);
    }else{
      const local=p.slice(Math.max(0,closest-5),closest+6).sort((a,b)=>Math.abs(a[0]-q)-Math.abs(b[0]-q)).slice(0,5);
      y[j]=exactMedian(local.map(([px,py,s])=>py+(q-px)*clip(s,-1.5,1.5)));
    }
  }return {y,near};
}
// Pairs that share an observed position also share its one-way distances for this wall.
function rayDistances(ray,heights){
  if(ray.heights!==heights){
    const {xx,y}=ray;
    const d=(ray.d??=zeros(xx.length));
    for(let j=0;j<d.length;j++)d[j]=Math.sqrt(xx[j]+(heights[j]-y)**2);
    ray.heights=heights;
  }
  return ray.d;
}
function* fit(observations,points,sign,grid,details,stationaryCandidates){
  const {x,knots,n,B,spacing,support,spatial}=grid,{y,near}=initialise(points,x),prior=zeros(n*4),rhs=zeros(n);
  for(let j=0;j<x.length;j++){
    const {idx,w}=B[j],weight=spatial?1:1/(1+(near[j]/2)**2);outer(prior,idx,w,weight);
    for(let k=0;k<4;k++)rhs[idx+k]+=w[k]*weight*y[j];
  }
  const reg=zeros(4*n),nr=observations.reduce((s,o)=>s+o.rs.length,0),strength=spatial?nr*physicalDesign.correctionPerEcho:.2*Math.max(nr/300,1);
  for(let j=0;j<n;j++)reg[j*4]=strength;
  for(let j=0;j<n-2;j++){outer(prior,j,[1,-2,1],spatial?grid.initialBending:.1);outer(reg,j,[1,-2,1],spatial?strength:strength*.5);}
  const pin=solve(prior,rhs,n);
  if(!pin)return null;
  let coef=pin;
  const hitGrid=new Int32Array(x.length),hitOffset=zeros(x.length),hitRange=zeros(x.length),order=[];
  const usedHit=new Uint8Array(x.length),usedEcho=new Uint8Array(observations.reduce((m,o)=>Math.max(m,o.rs.length),0));
  const unmatchedLoss=Math.sqrt(37)-1;
  const predictions=[],work={},residualCost=e=>.5*e*e;
  const pairIds=[],pairE=[],pairI=[],pairK=[];
  const samples=()=>({oi:new Uint32Array(nr),j:new Uint32Array(nr),h:zeros(nr),e:zeros(nr),weight:zeros(nr)});
  const rows=[samples(),samples()];
  function geometry(oi,j,h,heights){
    const {a,b,rayA,rayB}=observations[oi],k=j+(h>0?1:-1);
    const aj=heights[j]-a[1],bj=heights[j]-b[1],ak=heights[k]-a[1],bk=heights[k]-b[1];
    const g=aj/Math.max(1e-8,Math.sqrt(rayA.xx[j]+aj**2))+bj/Math.max(1e-8,Math.sqrt(rayB.xx[j]+bj**2));
    const next=ak/Math.max(1e-8,Math.sqrt(rayA.xx[k]+ak**2))+bk/Math.max(1e-8,Math.sqrt(rayB.xx[k]+bk**2));
    return g+Math.abs(h)*(next-g);
  }
  const scratch={idx:0,w:[1,0,0,0]},left=[],right=[];
  const candidates=stationaryCandidates?.(x,observations,sign),words=Math.ceil(x.length/32);
  function sample(c){
    const heights=zeros(B.length);
    for(let i=0;i<B.length;i++)heights[i]=value(c,B[i]);
    return heights;
  }
  function* evaluate(c,slot,heights=sample(c),prefetched){
    const matchedRows=rows[slot];
    let dataLoss=0,count=0;
    const bits=prefetched!==undefined?prefetched:candidates?yield candidates(heights):null;
    for(let oi=0;oi<observations.length;oi++){
      const {a,b,rs,rayA,rayB}=observations[oi],xxA=rayA.xx,xxB=rayB.xx;
      const minY=Math.max(sign*a[1],sign*b[1]);let nHits=0;
      function refine(j,center,d0,d1){
        if(Math.abs(d1-d0)<1e-12||sign*heights[j]<minY)return;
        const h=clip(-.5*(d0+d1)/(d1-d0),-.5,.5);
        const at=nHits++;
        hitGrid[at]=j;hitOffset[at]=h;hitRange[at]=center+.25*(d0+d1)*h;order[at]=at;
      }
      if(bits){
        const lengthAt=j=>Math.sqrt(xxA[j]+(heights[j]-a[1])**2)+Math.sqrt(xxB[j]+(heights[j]-b[1])**2);
        for(let w=0;w<words;w++){
          let mask=bits[oi*words+w];
          while(mask){
            const j=w*32+31-Math.clz32(mask&-mask);mask&=mask-1;
            if(j>0&&j<x.length-1){
              const center=lengthAt(j),d0=center-lengthAt(j-1),d1=lengthAt(j+1)-center;
              if(d0*d1<=0)refine(j,center,d0,d1);
            }
          }
        }
      }else{
        const da=rayDistances(rayA,heights),db=rayDistances(rayB,heights);
        let center=da[1]+db[1],d0=center-(da[0]+db[0]);
        for(let j=1;j<x.length-1;j++){
          const right=da[j+1]+db[j+1],d1=right-center;
          if(d0*d1<=0)refine(j,center,d0,d1);
          center=right;d0=d1;
        }
      }
      // Tiny extrema lists dominate. Strict comparison keeps equal ranges in grid order.
      if(nHits>24){
        order.length=nHits;
        order.sort((a,b)=>hitRange[a]-hitRange[b]);
      }else for(let i=1;i<nHits;i++){
        let k=i;
        while(k>0 && hitRange[order[k-1]]>hitRange[i]){order[k]=order[k-1];k--;}
        order[k]=i;
      }
      let resolved=0;
      for(let i=0;i<nHits;i++){
        const id=order[i];
        if(!resolved||hitRange[id]-hitRange[order[resolved-1]]>=.6)order[resolved++]=id;
      }
      if(spatial){
        predictions.length=resolved;
        for(let i=0;i<resolved;i++)predictions[i]=hitRange[order[i]];
        const pairs=partialRanges(rs,predictions,residualCost,matchBudget,observations[oi].rangeOrder,work);
        for(const [i,k] of pairs){
          const id=order[k],e=hitRange[id]-rs[i];
          matchedRows.oi[count]=oi;matchedRows.j[count]=hitGrid[id];matchedRows.h[count]=hitOffset[id];
          matchedRows.e[count]=e;matchedRows.weight[count]=1;count++;
          dataLoss+=.5*e*e;
        }
        dataLoss+=resolved*missedCost-pairs.length*matchBudget;
        continue;
      }
      let numPairs=0;
      for(let i=0;i<rs.length;i++){
        for(let k=0;k<resolved;k++){
          const e=hitRange[order[k]]-rs[i];
          if(e>=1.5)break;
          if(e> -1.5){
            pairIds[numPairs]=numPairs;pairE[numPairs]=e;pairI[numPairs]=i;pairK[numPairs]=k;numPairs++;
          }
        }
      }
      pairIds.length=numPairs;
      // Ties use the original enumeration order: measured echo first, then resolved hit.
      if(numPairs>1)pairIds.sort((a,b)=>Math.abs(pairE[a])-Math.abs(pairE[b])||a-b);
      usedEcho.fill(0,0,rs.length);usedHit.fill(0,0,resolved);
      let matched=0;
      for(const p of pairIds){
        const i=pairI[p],k=pairK[p],e=pairE[p];
        if(usedEcho[i]||usedHit[k])continue;
        usedEcho[i]=1;usedHit[k]=1;matched++;
        const id=order[k], j=hitGrid[id],h=hitOffset[id];
        const divisor=Math.hypot(1,e/.25);
        matchedRows.oi[count]=oi;matchedRows.j[count]=j;matchedRows.h[count]=h;
        matchedRows.e[count]=e;matchedRows.weight[count]=1/divisor;count++;
        dataLoss+=.0625*(divisor-1);
      }
      dataLoss+=(rs.length-matched)*.0625*unmatchedLoss;

    }
    const diff=c.map((v,j)=>v-pin[j]),rd=mul(reg,diff);
    return {heights,slot,count,dataLoss,rd,loss:dataLoss+.5*diff.reduce((s,v,i)=>s+v*rd[i],0)};
  }
  let state=yield* evaluate(coef,0);
  for(let it=0;it<(grid.iterations??10)&&state.count;it++){
    const H=reg.slice(),h=state.rd.map(v=>-v);
    const selected=rows[state.slot];
    for(let m=0;m<state.count;m++){
      const j=selected.j[m],offset=selected.h[m],e=selected.e[m];
      const g=geometry(selected.oi[m],j,offset,state.heights),at=x[j]+offset*.2;
      const {idx,w}=basis(at,knots,n,spacing,scratch,left,right);
      const weight=selected.weight[m];outer(H,idx,w,weight*g*g);
      for(let k=0;k<4;k++)h[idx+k]-=weight*g*w[k]*e;
    }
    const delta=solve(H,h,n);
    if(!delta)return null;
    let accepted=false,move=0;
    const steps=[1,.5,.25,.125];
    const trial=step=>coef.map((v,j)=>spatial?v+step*delta[j]:pin[j]+clip(v+step*delta[j]-pin[j],-2,2));
    const proposals=candidates?.batch?steps.map(trial):null;
    const heights=proposals?.map(sample);
    const masks=proposals?yield candidates.batch(heights):null;
    // Submit independent line-search candidates together but accept in the original order.
    for(let i=0;i<steps.length;i++){
      const c=proposals?.[i]??trial(steps[i]),next=yield* evaluate(c,1-state.slot,heights?.[i],masks?.[i]);
      if(next.loss<=state.loss+1e-12){move=Math.max(...c.map((v,i)=>Math.abs(v-coef[i])));coef=c;state=next;accepted=true;break;}
    }if(!accepted||move<.002)break;
  }
  let matches;
  if(details){
    const selected=rows[state.slot];
    matches=Array.from({length:state.count},(_,i)=>{
      const j=selected.j[i],h=selected.h[i],at=x[j]+h*.2;
      const y=state.heights[j]+Math.abs(h)*(state.heights[j+Math.sign(h)]-state.heights[j]);
      return {e:selected.e[i],g:geometry(selected.oi[i],j,h,state.heights),x:at,y,observationIndex:selected.oi[i],...(details==='compact'?{}:{b:basis(at,knots,n,spacing)})};
    });
  }
  const initialHeight=y,curves=[];let run=[];
  for(let j=0;j<x.length;j++){if(near[j]<=support){
      let y=state.heights[j];
      if(grid.physical){
        const [gain,b0,b1,b2]=grid.physical;
        const curvature=clip((state.heights[Math.max(0,j-5)]+state.heights[Math.min(x.length-1,j+5)])/2-y,-2,2);
        const dz=clip(initialHeight[j]-y,-3,3);
        y+=gain*clip(b0+b1*curvature+b2*dz,-.65,.65);
      }
      run.push([x[j],y]);
    }else{if(run.length>=2)curves.push(run);run=[];}}
  if(run.length>=2)curves.push(run);
  return {curves,cost:state.dataLoss/nr,matched:state.count,
    ...(details?{fit:{sign,points,x,prior:y,heights:state.heights,near,matches,...(spatial?{rangeLoss:state.dataLoss,support}:{})}}:{})};
}
export class EchoSpline {
  constructor({upper=false,side,fitAmbiguous=false,spacing=2,support,stationaryCandidates,initializer=spatialInitializer}={}){
    if(!isSpatialInitializer(initializer) && !['common-tangent','range-rate'].includes(initializer))throw new RangeError('Unknown EchoSpline initializer');
    this.initializer=initializer;
    this.side=side;this.fitAmbiguous=fitAmbiguous;this.upper=upper;this.referenceFit=upper;this.pairs=new Map();this.obs=[];this.tracks=[];
    this.spatial=isSpatialInitializer(initializer);
    this.fixedSupport=support??(this.spatial?null:8);
    this.stepDistances=[];
    this.grid={spacing,initialBending:initializer===previousSpatialInitializer?.4:physicalDesign.initialBending,support:this.fixedSupport,spatial:this.spatial,stationaryCandidates};this.straight=true;
  }
  // Build the grid only when a fit is requested. All rays must use the current
  // x array, including old measurements when the observed route expands left.
  prepareGrid(limits){
    const grid=this.grid;
    if(grid.limits!==limits){
      const [lo,hi]=limits,{spacing}=grid;
      const last=Math.floor((hi-lo)/.2);
      const length=last+1+Number(lo+(last+1)*.2<=hi);
      const x=Float64Array.from({length},(_,k)=>Math.min(hi,lo+k*.2));
      const knots=[lo,lo,lo,lo];
      for(let k=1;lo+k*spacing<hi;k++)knots.push(lo+k*spacing);
      knots.push(hi,hi,hi,hi);
      const n=knots.length-4;
      Object.assign(grid,{limits,x,knots,n,B:Array.from(x,u=>basis(u,knots,n,spacing))});
    }
    const x=grid.x;
    for(const {rayA,rayB} of this.obs)for(const ray of [rayA,rayB]){
      if(ray.grid===x)continue;
      // WebGPU masks need xx for exact checks but never use the full distance array.
      const xx=ray.xx=zeros(x.length);
      for(let i=0;i<x.length;i++)xx[i]=(x[i]-ray.x)**2;
      ray.grid=x;ray.d=null;ray.heights=null;
    }
  }
  observe(wire){
    this.limits=extendTrajectoryDomain(this.limits,wire.configs);
    const rays=new Map();
    function rayAt(p){
      const key=p[0]+','+p[1];
      if(!rays.has(key))rays.set(key,{x:p[0],y:p[1]});
      return rays.get(key);
    }
    for(const c of wire.configs){
      const key=c.i+','+c.j,rs=c.paths.map(p=>p.dHat),a=c.pHat_i,b=c.pHat_j;
      // Sort our private copy so unordered returns give identical accumulation order.
      if(this.consensusRadius && rs.length>1)rs.sort((a,b)=>a-b);
      this.echoMultiplicity?.addRanges(a,b,rs);
      if(!this.pairs.has(key))this.pairs.set(key,{frames:[],active:[]});
      const pair=this.pairs.get(key),frames=pair.frames,prev=frames.at(-1),p={t:wire.t,a,b,rs,va:[0,0],vb:[0,0]};
      if(this.initializer!=='range-rate' && prev && wire.t!==prev.t+1){
        // A missing pair packet also breaks the one-frame ellipse pairing.
        for(const track of pair.active)track.closed=true;
        pair.active=[];
      }
      if(prev){
        for(const [pos,vel] of [['a','va'],['b','vb']]){
          p[vel]=p[pos].map((v,i)=>v-prev[pos][i]);if(Math.abs(p[vel][0]-1)>1e-9||Math.abs(p[vel][1])>1e-9)this.straight=false;
          prev[vel]=frames.length<2?p[vel]:p[pos].map((v,i)=>(v-frames.at(-2)[pos][i])/2);
        }
      }
      if(this.spatial && this.fixedSupport===null && prev && prev.t+1===p.t)
        this.stepDistances.push(Math.abs(midpoint(p)-midpoint(prev)));
      frames.push(p);
      if(rs.length){
        if(this.spatial && rs.length>1)p.rangeOrder=rangeOrder(rs);
        p.rayA=rayAt(a);p.rayB=rayAt(b);this.obs.push(p);
      }
      if(this.spatial && !rs.length){
        // A received zero-echo packet may bridge one missing detection, never two.
        pair.active=pair.active.filter(tr=>{
          const keep=tr.at(-1).p.t===p.t-1;
          tr.closed=!keep;
          return keep;
        });
        continue;
      }
      const pred=this.spatial?pair.active.map(tr=>forecastRange(tr,p)):pair.active.map(tr=>{const last=tr.at(-1).r,n=Math.min(tr.length-1,3);return last+(n?clip((last-tr[tr.length-1-n].r)/n,-1.8,1.8):0);});
      const next=[],used=new Set();
      const matches=!this.spatial && this.referenceFit?minimumAssignment(pred.length,rs.length,(i,j)=>Math.abs(pred[i]-rs[j])):match(pred,rs);
      for(const tr of pair.active)tr.closed=true;
      for(const [i,j] of matches)if(Math.abs(pred[i]-rs[j])<=3.25){
        const tr=pair.active[i];
        if(this.spatial){
          const direction=Math.sign(midpoint(p)-midpoint(tr.at(-1).p));
          if(direction && tr.direction && direction!==tr.direction)tr.monotone=false;
          if(direction)tr.direction=direction;
        }
        tr.closed=false;tr.push({r:rs[j],p});next.push(tr);used.add(j);
      }
      rs.forEach((r,j)=>{if(!used.has(j)){
        const tr=[{r,p}];if(this.spatial)tr.monotone=true;
        next.push(tr);this.tracks.push(tr);
      }});
      pair.active=next;
    }
  }
  step(wire,details=false){this.observe(wire);return this.estimate(details); }
  // Additional CNN evidence uses the same measured-prefix tracks, leaving the spline and its cache unchanged.
  // Returns two [P,(x,y,dy/dx)] lists; O(track rows) work on a straight route.
  cnnPoints(sign){
    return [3,5].map(window=>{
      const points=[];
      for(const tr of this.tracks)if(tr.length>=5)for(let j=0;j<tr.length;j++){
        const [r,rate]=smoothed(tr,j,window);
        for(const p of inversePoint(tr[j].p,r,rate,sign,this.straight,this.referenceFit,.08,.997))
          if(p[0]>=this.limits[0]&&p[0]<=this.limits[1])points.push(p);
      }
      return points;
    });
  }
  estimate(details=false){
    const fit=this.estimateMaps(details,this.grid.stationaryCandidates);
    let step=fit.next();
    while(!step.done)step=fit.next(step.value);
    return step.value;
  }
  async estimateAsync(details,gpu){
    const fit=this.estimateMaps(details,(x,obs,sign)=>gpu.bind(x,obs,sign));
    let step=fit.next();
    while(!step.done)step=fit.next(await step.value);
    return step.value;
  }
  *estimateMaps(details,stationaryCandidates){
    if(this.echoMultiplicity)this.grid=this.echoMultiplicity.multiple?this.referenceGrid:this.compactGrid;
    let best=null,ambiguous=false;
    const candidates=[];
    const signs=this.side==='lower'?[-1]:this.upper || this.side==='upper'?[1]:[1,-1],sides=signs.map(()=>[]);
    if(this.initializer!=='range-rate'){
      if(this.spatial && this.fixedSupport===null && this.grid!==this.compactGrid)
        this.grid.support=this.stepDistances.length?exactMedian(this.stepDistances.slice()):0;
      const contacts=this.consensusRadius && this.limits && upperContacts(this.pairs,this.limits,this.consensusRadius,this.contactCache);
      if(contacts && contacts.length>=5)sides[0]=contacts;
      else tangentSupports(this.tracks,signs,this.limits,sides,this.spatial?trackNoise(this.tracks):undefined);
    }
    else for(const tr of this.tracks)if(tr.length>=5)for(let j=0;j<tr.length;j++){
      const row=tr[j];
      // A closed track also has fixed edge windows: the following pair frame completed its last velocity.
      let roots=row.straight===this.straight?row.roots:null;
      if(!roots){
        const [r,rate]=smoothed(tr,j);
        roots=signs.map(sign=>inversePoint(row.p,r,rate,sign,this.straight,this.referenceFit));
        if(tr.closed || (tr.length>=9&&j+4<tr.length)){row.straight=this.straight;row.roots=roots;}
      }
      for(let i=0;i<sides.length;i++)for(const q of roots[i]){
        // Cache the geometric roots independently of the expanding search limits.
        if(q[0]>=this.limits[0]&&q[0]<=this.limits[1])sides[i].push(details?q.slice():q);
      }
    }
    if(sides.some(points=>points.length>=5))this.prepareGrid(this.limits);
    for(let i=0;i<signs.length;i++){
      const sign=signs[i],pts=sides[i];
      if(pts.length<5)continue;
      // Every measured track initializes the spline. Refine on regularly spaced prefixes
      // including the most recent frame when an ordinary upper-wall estimator requests it.
      const stride=this.grid.refineStride??1, last=this.obs.at(-1)?.t;
      const rows=stride===1?this.obs:this.obs.filter(row=>row.t===last || (row.t-1)%stride===0);
      const candidate=yield* fit(rows,pts,sign,this.grid,details,stationaryCandidates);
      if(!candidate)continue;
      if(this.spatial)candidates.push(candidate);
      if(!best||candidate.cost<best.cost-1e-10){best=candidate;ambiguous=false;}
      else if(Math.abs(candidate.cost-best.cost)<=1e-10)ambiguous=true;
    }
    const rangeCount=this.obs.reduce((s,o)=>s+o.rs.length,0);
    if(this.side==='both' && candidates.length){
      return {curves:candidates.flatMap(c=>c.curves),matchedEchoes:best.matched,rangeCount,ambiguous:false,
        ...(details?{sideFits:candidates.map(c=>({curves:c.curves,fit:c.fit}))}:{})};
    }
    if(candidates.length===2){
      const gap=rangeCount*Math.abs(candidates[1].cost-candidates[0].cost);
      if(ambiguous || gap<confidenceGap){
        return {curves:candidates.flatMap(c=>c.curves),matchedEchoes:best.matched,rangeCount,ambiguous:true,
          ...(details&&this.fitAmbiguous?{sideFits:candidates.map(c=>({curves:c.curves,fit:c.fit}))}:{})};
      }
    }
    return {...(details && !ambiguous && best?{fit:best.fit}:{}),curves:ambiguous?[]:best?.curves??[],matchedEchoes:best?.matched??0,rangeCount,ambiguous};
  }
}
