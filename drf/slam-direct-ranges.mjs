// All input coordinates are local to V1's first fix, in metres. Only ranges and
// measured per-vehicle displacements from the received prefix enter this module.
import {physicalDesign} from './echospline-spatial.mjs?v=20261204-derived';

const dot=(a,b)=>a[0]*b[0]+a[1]*b[1];
const sub=(a,b)=>[a[0]-b[0],a[1]-b[1]];
const dist=(a,b)=>Math.hypot(a[0]-b[0],a[1]-b[1]);

// EchoSpline's Gaussian range objective is in m² at its calibrated echo SD.
// Combine independent range and endpoint displacement variances in the same units.
// A micrometre floor represents a numerically exact simulated measurement.
export function rangeWeight(sigmaD,odomVariance){
  return physicalDesign.sigma**2/Math.max(1e-12,sigmaD*sigmaD+odomVariance);
}

// Accumulate 0.5*w*(|s_i+u_i - s_j-u_j|-dHat)^2. If H,g are supplied,
// add its Gauss–Newton normal equations with V1 removed. O(T V²) time.
export function directObjective(frames,starts,h,b){
  let loss=0;
  for(const {moves,directRanges} of frames)for(const {i,j,dHat,weight} of directRanges){
    const dx=starts[i][0]-starts[j][0]+moves[i][0]-moves[j][0];
    const dy=starts[i][1]-starts[j][1]+moves[i][1]-moves[j][1];
    const d=Math.hypot(dx,dy),residual=d-dHat;
    loss+=.5*weight*residual*residual;
    if(!h||d<1e-9)continue;
    const row=[];
    for(const [v,sign] of [[i,1],[j,-1]])if(v>0){
      row.push([2*v-2,sign*dx/d],[2*v-1,sign*dy/d]);
    }
    for(const [k,x] of row){
      b[k]-=weight*x*residual;
      for(const [l,y] of row)h[k][l]+=weight*x*y;
    }
  }
  return loss;
}

// For the V1-to-j baseline s, |s+v_t|² = |s|²+2 v_t·s+|v_t|².
// Centering removes the unknown intercept. Recover starts only when each V1
// baseline experiences two independent, noise-resolvable directions of motion.
// This is a sufficient observability check; a partial or degenerate star abstains.
export function motionRangeSeed(frames,n){
  const links=Array.from({length:n},()=>[]);
  for(const {moves,directRanges,odomVariance} of frames)for(const {i,j,dHat,sigmaD,weight} of directRanges)if(i===0){
    const v=sub(moves[j],moves[i]),r2=dHat*dHat-sigmaD*sigmaD;
    links[j].push({v,z:.5*(r2-dot(v,v)),w:weight/Math.max(1,dHat*dHat),odomVariance,sigmaD});
  }
  const starts=[[0,0]];
  for(let j=1;j<n;j++){
    const rows=links[j];
    if(rows.length<3)return null;
    let mass=0,mx=0,my=0,mz=0,mv=0,rangeVariance=0,squaredWeights=0;
    for(const {v,z,w,odomVariance,sigmaD} of rows){
      mass+=w;mx+=w*v[0];my+=w*v[1];mz+=w*z;mv+=w*odomVariance;
      rangeVariance+=w*sigmaD*sigmaD;squaredWeights+=w*w;
    }
    mx/=mass;my/=mass;mz/=mass;
    let xx=0,xy=0,yy=0,xz=0,yz=0;
    for(const {v,z,w} of rows){
      const x=v[0]-mx,y=v[1]-my;
      xx+=w*x*x;xy+=w*x*y;yy+=w*y*y;xz+=w*x*(z-mz);yz+=w*y*(z-mz);
    }
    const det=xx*yy-xy*xy,largest=(xx+yy+Math.hypot(xx-yy,2*xy))/2;
    // Weak relative manoeuvres must exceed odometry jitter and the standard
    // error of repeated ranges before they can identify absolute orientation.
    const effectiveCount=mass*mass/squaredWeights;
    if(!(largest>0&&det/largest>Math.max(mass*1e-12,largest*1e-9,mv,rangeVariance/effectiveCount)))return null;
    starts.push([(yy*xz-xy*yz)/det,(xx*yz-xy*xz)/det]);
  }
  return starts;
}

// Inter-vehicle ranges measured at their initial relative displacements define
// a planar shape up to rigid
// rotation/translation and reflection. Use the longest baseline for trilateration
// and a third vehicle for handedness. No world axis or vehicle ordering is inferred.
export function rangeShape(frames,n){
  const pairs=new Map();
  for(const {moves,directRanges} of frames)for(const {i,j,dHat,weight} of directRanges){
    // Equal measured displacements cancel, so repeated ranges observe the same
    // initial baseline. Different relative displacements stay in directObjective.
    if(dist(moves[i],moves[j])>1e-8)continue;
    const key=i*n+j;
    if(!pairs.has(key))pairs.set(key,{i,j,sum:0,mass:0});
    const pair=pairs.get(key);
    pair.sum+=weight*dHat;pair.mass+=weight;
  }
  if(pairs.size!==n*(n-1)/2)return null;
  const d=Array.from({length:n},()=>new Float64Array(n));
  let a=0,b=0,length=0;
  for(const {i,j,sum,mass} of pairs.values()){
    d[i][j]=d[j][i]=Math.max(0,sum/mass);
    if(d[i][j]>length){length=d[i][j];a=i;b=j;}
  }
  if(length<1e-6)return null;
  const points=Array.from({length:n},(_,i)=>{
    const x=(d[a][i]**2+length**2-d[b][i]**2)/(2*length);
    return [x,Math.sqrt(Math.max(0,d[a][i]**2-x*x))];
  });
  points[a]=[0,0];points[b]=[length,0];
  let third=a;
  for(let i=0;i<n;i++)if(points[i][1]>points[third][1])third=i;
  for(let i=0;i<n;i++){
    const p=points[i],opposite=[p[0],-p[1]];
    if(Math.abs(dist(opposite,points[third])-d[third][i])<Math.abs(dist(p,points[third])-d[third][i]))p[1]=-p[1];
  }
  return points.map(p=>sub(p,points[0]));
}

// Align the measured shape's y projections to an echo-derived height seed. When
// an echo track also provides x information, include it. Retain both possible
// handednesses for a full echo+range fit; distances alone cannot choose between them.
export function alignRangeShape(shape,seed,hasX){
  const variants=[];
  for(const side of [1,-1]){
    let best=Infinity,angle=0;
    const score=theta=>{
      const c=Math.cos(theta),s=Math.sin(theta);
      let loss=0;
      for(let i=1;i<shape.length;i++){
        const [a,b]=shape[i],dy=a*s+b*c-seed[i][1];
        loss+=dy*dy+(hasX?(side*(a*c-b*s)-seed[i][0])**2:0);
      }
      if(loss<best){best=loss;angle=theta;}
    };
    let step=Math.PI/16;
    for(let k=0;k<32;k++)score(k*step);
    for(let k=0;k<12;k++){
      const center=angle;step/=2;score(center-step);score(center+step);
    }
    const c=Math.cos(angle),s=Math.sin(angle);
    variants.push(shape.map(([a,b])=>[side*(a*c-b*s),a*s+b*c]));
  }
  return variants;
}
