import {driveNoise} from './drive-sensors.mjs';
import {estimateSlamWall} from './slam-wall-continuity.mjs?v=20261214-spans';
import {heightVotes} from './drive-height.mjs';
import {driveSlamRevision,slamVariantName} from './right-methods.mjs?v=20261214-drive&geom=2&spans=1';
import {readRanges,fitDistances} from './slam-range-only.mjs?v=20261214-drive&geom=2&spans=1';
import {readEchoLinks,associations,curveReflectors,reflectedPath} from './slam-echo-only.mjs?v=20261214-drive&geom=2&spans=1';
import {directObjective,rangeShape} from './slam-direct-ranges.mjs';
import {solve} from './pspt-math.mjs';
import {EchoSpline} from './echospline.mjs?v=20261214-drive';
import {configureKnownSpline} from './known-spline.mjs?v=20261213-consensus';

const {dt,speed,yawRate,heading,start}=driveNoise;
const stride=5;
export function driveProtocol({rightMethod:id,wallSide='upper'}){
  const survey=id==='drive-slam-survey',slamVariant=survey?'drive-survey':'drive';
  return {id,slamVariant,name:slamVariantName(id,slamVariant),revision:driveSlamRevision+(survey?'-survey':''),
    curves:true,threshold:null,mapUpdateStride:stride,
    training:survey||wallSide==='both'?'None':'Relative heights fitted on 32,762 independent static triples. No trajectories.',
    description:'No APs. Signed speed and turn rate over the interval ending now, with a single noisy bearing at first motion.',
    parameters:{wallSide,useOdometry:true,useDirectRanges:true,referenceVehicle:1,knownStartVehicle:1,
      knownStartVehicles:'reference-only',...(survey?{otherStartSdM:start}:{}),
      forwardOnly:false,learnedMotion:false,knownInitialHeading:false,firstMotionBearingSdRad:heading,
      intervalS:dt,speedSdMps:speed,yawRateSdRadPerS:yawRate,poseInputs:'drive-sensors-echoes-and-direct-ranges',
      poseUpdate:survey?'Joint EKF with a noisy initial survey, direct ranges and reflected ranges matched to the preceding map':
        'Fit both handednesses to the received odometry and ranges. Replay the EKF at each registration. Initial orientation can be ambiguous.',
      wallReadout:'EchoSpline on the received prefix. Published past poses are never overwritten.'}};
}

const plus=([x,y],[a,b])=>[x+a,y+b];
const copy=p=>p.map(q=>q.slice());
const matrix=n=>Array.from({length:n},()=>new Float64Array(n));

// Joint [x,y,ψ] per car with a one-time noisy survey. Predict by rotating
// the body axis then integrating the signed interval speed. The measured
// segment's direction is the updated ψ; it is not a mid-interval tangent.
// F has only two off-diagonal entries (-Δy,Δx) per car. Apply P←FPFᵀ
// in place, injecting yaw noise before translation and speed noise after it.
// Each scalar range update uses PHᵀ with H the opposite unit baselines.
// Work O((1+E)V²), storage O(V²), Float64, distances in m, angles in rad.
function fleetFilter(starts,sd=start){
  const m=3*starts.length,P=matrix(m),state=starts.flatMap(([x,y])=>[x,y,0]);
  for(let i=3;i<m;i+=3)P[i][i]=P[i+1][i+1]=sd**2;
  return (controls,ranges,links,walls,sigma)=>{
    controls?.forEach(({speed:v,yawRate:w,headingRad},i)=>{
      const a=3*i,b=a+1,h=a+2;
      if(headingRad!==undefined){
        state[h]=headingRad;
        P[h][h]=heading**2;
      }else{
        state[h]+=dt*w;
        P[h][h]+=(dt*yawRate)**2;
      }
      const c=Math.cos(state[h]),s=Math.sin(state[h]),dx=dt*v*c,dy=dt*v*s;
      state[a]+=dx;state[b]+=dy;
      for(let k=0;k<m;k++){P[a][k]-=dy*P[h][k];P[b][k]+=dx*P[h][k];}
      for(let k=0;k<m;k++){P[k][a]-=dy*P[k][h];P[k][b]+=dx*P[k][h];}
      const q=(dt*speed)**2;
      P[a][a]+=c*c*q;P[b][b]+=s*s*q;
      P[a][b]+=c*s*q;P[b][a]+=c*s*q;
    });
    const u=new Float64Array(m);
    function update(a,b,x,y,X,Y,residual,noise){
      for(let k=0;k<m;k++)u[k]=x*P[k][a]+y*P[k][a+1]+X*P[k][b]+Y*P[k][b+1];
      const variance=noise+x*u[a]+y*u[a+1]+X*u[b]+Y*u[b+1];
      for(let k=0;k<m;k++){
        const gain=u[k]/variance;
        state[k]+=gain*residual;
        for(let l=0;l<m;l++)P[k][l]-=gain*u[l];
      }
    }
    for(const {i,j,dHat,weight} of ranges){
      const a=3*i,b=3*j,dx=state[a]-state[b],dy=state[a+1]-state[b+1],d=Math.hypot(dx,dy);
      if(d<1e-8)continue;
      update(a,b,dx/d,dy/d,-dx/d,-dy/d,dHat-d,1/weight);
    }
    const pose=i=>[state[3*i],state[3*i+1]];
    // Only the preceding supported map can constrain a new return. Limit
    // information from correlated wall fits and reject large innovations.
    if(walls?.length){
      const rows=associations(starts.map((_,i)=>pose(i)),links,walls,sigma,.15);
      for(const {i,j,hit,e} of rows){
        const z=reflectedPath(pose(i),pose(j),hit.wall);
        if(!z)continue;
        const r=hit.length-e-z.length;
        if(Math.abs(r)<2*sigma)update(3*i,3*j,...z.ga,...z.gb,r,(sigma**2+.25)*Math.max(4,rows.length)*starts.length);
      }
    }
    return starts.map((_,i)=>pose(i));
  };
}

// V1-only survey: s_i is the unknown starting offset from V1, s_0=0.
// Minimize weighted residuals ||s_i+u_it-s_j-u_jt||-d_ijt, using shared
// echoes as soft constraints on s_iy-s_jy. The Huber term is a geometric
// preference, not an independent range likelihood. O(T E + V³) per GN step.
function register(frames,shape,last){
  const n=shape.length,m=2*n-2;
  function objective(rows,p,H,b){
    let loss=directObjective(rows,p,H,b);
    for(const {votes} of rows)for(const {i,j,y} of votes){
      const r=p[i][1]-p[j][1]-y,a=2*i-1,c=2*j-1;
      const w=.18/Math.max(1,Math.abs(r)/2);
      loss+=.18*(Math.abs(r)<=2?r*r/2:2*Math.abs(r)-2);
      if(!H)continue;
      if(i){H[a][a]+=w;H[a][c]-=w;H[c][a]-=w;b[a]-=w*r;}
      H[c][c]+=w;b[c]+=w*r;
    }
    return loss;
  }
  const coarse=frames.filter((_,k)=>k%Math.ceil(frames.length/6)===0||k===frames.length-1);
  const proposals=last?[last]:[],hypotheses=[];
  // Revisit both handednesses as new independent motion becomes available.
  for(const sign of [1,-1]){
    let best=Infinity,seed;
    for(let k=0;k<32;k++){
      const a=k*Math.PI/16,c=Math.cos(a),s=Math.sin(a);
      const p=shape.map(([x,y])=>[c*x-sign*s*y,s*x+sign*c*y]);
      const v=objective(coarse,p);
      if(frames.length<=10)hypotheses.push({v,p});
      if(v<best){best=v;seed=p;}
    }
    proposals.push(seed);
  }
  let best=Infinity,offsets;
  for(let p of proposals){
    let cost=objective(frames,p);
    for(let step=0;step<6;step++){
      const H=matrix(m),b=new Float64Array(m);
      for(let i=0;i<m;i++)H[i][i]=.02;
      objective(frames,p,H,b);
      const d=solve(H,b);
      const next=p.map(([x,y],i)=>i?[x+d[2*i-2],y+d[2*i-1]]:[0,0]);
      const value=objective(frames,next);
      if(value>=cost)break;
      p=next;cost=value;
      if(Math.max(...d.map(Math.abs))<.001)break;
    }
    if(cost<best){best=cost;offsets=p;}
  }
  // Use the spread of the coarse rotation/reflection scores for the
  // displayed point estimate while baseline direction is unresolved.
  // A unimodal fit uses the refined positions. Never fit the map at an
  // average of mutually exclusive poses.
  if(!hypotheses.length)return {offsets};
  const low=Math.min(...hypotheses.map(h=>h.v));
  const mean=shape.map(()=>[0,0]);
  let total=0;
  for(const {v,p} of hypotheses){
    const w=Math.exp((low-v)/Math.max(1,n/2));
    total+=w;
    for(let i=1;i<n;i++){mean[i][0]+=w*p[i][0];mean[i][1]+=w*p[i][1];}
  }
  for(const p of mean){p[0]/=total;p[1]/=total;}
  const ambiguous=mean.some(([x,y],i)=>Math.hypot(x,y)<.9*Math.hypot(...shape[i]));
  return {offsets,mean:ambiguous?mean:null};
}

// Input: current projected packet only. Output: online positions[V][2] and
// wall polylines in the starting world frame. A new registration revises
// internal map coordinates on the received prefix, never past outputs.
// O(T(E+V)) packet storage plus the spline grid. With E links and R
// reflected paths per frame, store O(T R) path data. A V1 re-registration
// replays O(T(1+E)V²) filter work. Only map publication uses the horizon.
export function makeDriveSlam({vehicles:n,sigmaD,wallSide='upper',snapshots,rightMethod}){
  const surveyed=rightMethod==='drive-slam-survey',frames=[],angles=Array(n);
  let rigid=true;
  let moves=Array.from({length:n},()=>[0,0]),anchor,filter,shape,offsets,wall={curves:[]},walls=[];
  return {step(packet){
    const {t,slamDrive:controls,slamAnchorStart,slamDriveStarts}=packet;
    if(t!==frames.length+1)throw new RangeError('Nonconsecutive drive measurements');
    const directRanges=readRanges(packet.slamDirectRanges,n,sigmaD);
    const links=readEchoLinks(packet.configs,n);
    if(t===1){
      if(!surveyed&&directRanges.length!==n*(n-1)/2)throw new RangeError('Drive registration needs a complete initial range graph');
      if(slamAnchorStart?.length!==2 || !slamAnchorStart.every(Number.isFinite))throw new RangeError('Missing V1 origin');
      anchor=slamAnchorStart.slice();
      if(surveyed){
        if(slamDriveStarts?.length!==n||slamDriveStarts[0].some((x,k)=>x!==anchor[k]))throw new RangeError('Inconsistent drive survey');
        filter=fleetFilter(slamDriveStarts);
      }
    }else{
      if(controls?.length!==n)throw new RangeError('Missing drive control');
      const next=angles.slice();
      moves=moves.map((p,i)=>{
        const {speed:v,yawRate:w,headingRad}=controls[i];
        if(headingRad!==undefined){
          if(angles[i]!==undefined)throw new RangeError('Repeated drive heading');
          next[i]=headingRad;
        }else if(angles[i]!==undefined)next[i]+=w*dt;
        else if(v===0)return p;
        else throw new RangeError('Missing departure bearing');
        return plus(p,[dt*v*Math.cos(next[i]),dt*v*Math.sin(next[i])]);
      });
      next.forEach((v,i)=>angles[i]=v);
    }
    let mean;
    const frame={moves,directRanges,links,controls};
    const mapUpdated=t%stride===0 || t===snapshots;
    if(surveyed){
      frame.poses=filter(controls,directRanges,links,walls,Math.max(.05,sigmaD));
      frames.push(frame);
    }else{
      frame.votes=heightVotes(links,directRanges,moves,wallSide);
      // Exact common translation and no height cue leave every rotation
      // feasible, even after the normal startup averaging period.
      rigid &&= !frame.votes.length && moves.every(([x,y])=>x===moves[0][0]&&y===moves[0][1]);
      if(t===1){
        shape=rangeShape([frame],n);
        if(!shape)throw new RangeError('Drive registration needs a complete initial range graph');
        const fit=fitDistances(shape,directRanges,10);
        shape=fit.map(([x,y])=>[x-fit[0][0],y-fit[0][1]]);
      }
      frames.push(frame);
      if(t<=10||t%stride===0){
        ({offsets,mean}=register(frames,shape,offsets));
        // Re-linearize at the new geometry, discarding the previous posterior.
        // The loose offset regularizer is data-dependent, not a second survey.
        filter=fleetFilter(offsets.map(p=>plus(anchor,p)),1);
        for(const f of frames)f.poses=filter(f.controls,f.directRanges);
      }else frame.poses=filter(controls,directRanges);
    }
    if(mapUpdated){
      const spline=new EchoSpline({side:wallSide});
      if(wallSide==='upper')configureKnownSpline(spline,{spacing:2,support:2,bending:2,iterations:10,stride:1,consensusRadius:8},sigmaD);
      for(const [k,f] of frames.entries()){
        const p=f.poses;
        spline.observe({t:k+1,configs:f.links.map(({i,j,paths})=>({i:i+1,j:j+1,pHat_i:p[i],pHat_j:p[j],paths}))});
      }
      wall=estimateSlamWall(spline,sigmaD).wall;
      if(surveyed&&t%stride===0)walls=curveReflectors(wall.supportedCurves??wall.curves,frame.poses,1);
    }
    if(!surveyed && rigid && t>10)mean=moves.map(()=>[0,0]);
    const ambiguous=!!mean||(!surveyed&&t===1);
    const report=mean?moves.map((u,i)=>plus(anchor,plus(u,mean[i]))):frame.poses;
    return {t,candidates:[],mapUpdated,...wall,anchorWorld:anchor.slice(),posePopulation:'all',ambiguous,
      estimatedPoses:copy(report),poseEvidence:{directRangeCount:directRanges.length,
        observedVehicles:n,unresolvedOrientation:ambiguous,priorOnly:!directRanges.length}};
  }};
}
