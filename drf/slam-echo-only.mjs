// Echo-only bistatic SLAM. All coordinates and lengths use metres.
// Only the first survey and ordered receiver packets enter the pose estimator.
import {EchoTangentMap,completeTangentMap} from './echo-tangent-map.mjs';
import {estimateSlamWall} from './slam-wall-continuity.mjs?v=20261214-spans';
import {EchoSpline} from './echospline.mjs?v=20261208-upper-map-speed';
import {spatialInitializer} from './echospline-spatial.mjs?v=20261204-derived';
import {solve} from './pspt-math.mjs';

const dot=(a,b)=>a[0]*b[0]+a[1]*b[1];
const distance=(a,b)=>Math.hypot(a[0]-b[0],a[1]-b[1]);
const copy=points=>points.map(p=>p.slice());
const finitePoint=p=>Array.isArray(p)&&p.length===2&&Number.isFinite(p[0])&&Number.isFinite(p[1]);
const matrix=n=>Array.from({length:n},()=>Array(n).fill(0));

// For endpoints on one side of a planar reflector, the specular path equals
// the distance to the transmitter's mirror image. The contact must lie on the
// finite reflector. The gradients follow by differentiating this distance.
export function reflectedPath(a,b,wall){
  const {n,c,lo,hi}=wall,tx=n[1],ty=-n[0],ha=c-dot(a,n),hb=c-dot(b,n);
  if(ha<=0||hb<=0)return null;
  const at=tx*a[0]+ty*a[1],bt=tx*b[0]+ty*b[1],d=at-bt,h=ha+hb;
  const contact=(hb*at+ha*bt)/h;
  if(contact<lo||contact>hi)return null;
  const length=Math.hypot(d,h);
  return {length,contact,ga:[(d*tx-h*n[0])/length,(d*ty-h*n[1])/length],
    gb:[(-d*tx-h*n[0])/length,(-d*ty-h*n[1])/length]};
}

function wallSegment(a,b,side,extension){
  const len=distance(a,b);
  if(len<1e-6)return null;
  const n=[-side*(b[1]-a[1])/len,side*(b[0]-a[0])/len],c=dot(a,n);
  const ta=n[1]*a[0]-n[0]*a[1],tb=n[1]*b[0]-n[0]*b[1];
  return {n,c,lo:Math.min(ta,tb)-extension,hi:Math.max(ta,tb)+extension};
}

// At a surveyed pose and trial unit normal n, one echo r gives the wall offset
// c = (n·(a+b) + sqrt(r² - |a-b|² + (n·(a-b))²))/2. Vote across distinct
// pairs. A multi-return link never gets multiple votes for the same hypothesis.
export function initialReflectors(poses,links,sigma){
  if(links.filter(link=>link.paths.length).length<3)return [];
  function trial(theta){
    const n=[Math.cos(theta),Math.sin(theta)],proposals=[];
    for(const [k,{i,j,paths}] of links.entries()){
      const a=poses[i],b=poses[j],u=dot(a,n),v=dot(b,n),d=distance(a,b);
      for(const {dHat:r} of paths){
        const rad=r*r-d*d+(u-v)**2;
        if(r<=d||rad<0)continue;
        proposals.push({c:(u+v+Math.sqrt(rad))/2,k});
      }
    }
    proposals.sort((a,b)=>a.c-b.c);
    const counts=new Map();let best=0,c=0,start=0;
    for(let end=0;end<proposals.length;end++){
      const right=proposals[end];counts.set(right.k,(counts.get(right.k)??0)+1);
      while(right.c-proposals[start].c>Math.max(.15,2*sigma)){
        const k=proposals[start++].k,num=counts.get(k)-1;
        if(num)counts.set(k,num);else counts.delete(k);
      }
      if(counts.size>best){best=counts.size;c=proposals[(start+end)>>1].c;}
    }
    if(best<3)return null;
    const wall={n,c,lo:-Infinity,hi:Infinity},contacts=[];
    let loss=0;
    for(const {i,j,paths} of links){
      if(!paths.length)continue;
      const hit=reflectedPath(poses[i],poses[j],wall);
      const e=hit?Math.min(...paths.map(p=>Math.abs(hit.length-p.dHat))):Infinity;
      loss+=Math.min(9,(e/sigma)**2);
      if(e<3*sigma)contacts.push(hit.contact);
    }
    if(contacts.length<3)return null;
    wall.lo=Math.min(...contacts);wall.hi=Math.max(...contacts);
    return {wall,loss,theta};
  }
  const step=Math.PI/36,grid=Array.from({length:72},(_,k)=>trial(k*step));
  const minima=grid.filter((row,k)=>row&&row.loss<=(grid[(k+71)%72]?.loss??Infinity)&&row.loss<=(grid[(k+1)%72]?.loss??Infinity));
  minima.sort((a,b)=>a.loss-b.loss);
  const refined=[];
  for(const row of minima.slice(0,6)){
    let best=row,h=step;
    for(let k=0;k<5;k++){
      h/=2;
      const middle=best.theta;
      for(const angle of [middle-h,middle+h]){
        const candidate=trial(angle);
        if(candidate&&candidate.loss<best.loss)best=candidate;
      }
    }
    refined.push(best);
  }
  refined.sort((a,b)=>a.loss-b.loss);
  if(!refined.length)return [];
  const chosen=[refined[0]];
  for(const r of refined.slice(1))if(r.loss<=refined[0].loss+2&&dot(r.wall.n,chosen[0].wall.n)<-.5){
    chosen.push(r);break;
  }
  return chosen.map(r=>r.wall);
}

// Estimate additional local tangent patches where independent pairs sample
// different wall arcs. A second wall must have actual residual multi-echo
// support after removing the returns explained by the first wall.
export function localReflectors(poses,links,sigma,global=initialReflectors(poses,links,sigma)){
  if(!global.length)return [];
  const primary=global[0],out=[primary],tau=[primary.n[1],-primary.n[0]];
  const available=links.filter(l=>l.paths.length);
  if(available.filter(l=>l.paths.length>1).length>=3){
    const remaining=available.map(l=>{
      const h=reflectedPath(poses[l.i],poses[l.j],{...primary,lo:-Infinity,hi:Infinity});
      if(!h||l.paths.length<2)return {...l,paths:[]};
      let best=0;
      for(let k=1;k<l.paths.length;k++)if(Math.abs(l.paths[k].dHat-h.length)<Math.abs(l.paths[best].dHat-h.length))best=k;
      return {...l,paths:l.paths.filter((_,k)=>k!==best)};
    });
    const extra=initialReflectors(poses,remaining,sigma).find(w=>dot(w.n,primary.n)<-.5);
    if(extra)out.push(extra);
  }
  if(out.length===1&&global[1])out.push(global[1]);
  if(available.length<12)return out;
  const byLocation=available.map(l=>({u:(dot(poses[l.i],tau)+dot(poses[l.j],tau))/2,l})).sort((a,b)=>a.u-b.u);
  const width=Math.max(8,Math.ceil(.45*available.length));
  for(const f of [0,.5,1]){
    const start=Math.round(f*(available.length-width)),nearby=byLocation.slice(start,start+width).map(p=>p.l);
    const patch=initialReflectors(poses,nearby,sigma).find(w=>Math.abs(dot(w.n,primary.n))>.7);
    if(patch)out.push(patch);
  }
  return out;
}

function initialCurve({n,c,lo,hi}){
  if(hi-lo<.1)return [];
  return [lo,hi].map(t=>[n[0]*c+n[1]*t,n[1]*c-n[0]*t]);
}

// Approximate the last fitted spline by local tangent segments. A one-knot
// continuation at its measured ends allows online registration just past the fit.
export function curveReflectors(curves,poses,spacing){
  const walls=[];
  for(const curve of curves){
    let first=0;
    for(let k=1;k<curve.length;k++){
      if(k!==curve.length-1&&distance(curve[first],curve[k])<spacing/2)continue;
      const a=curve[first],b=curve[k],mid=[(a[0]+b[0])/2,(a[1]+b[1])/2];
      let closest=poses[0];
      for(const p of poses)if(distance(p,mid)<distance(closest,mid))closest=p;
      const side=(b[0]-a[0])*(closest[1]-mid[1])-(b[1]-a[1])*(closest[0]-mid[0])<0?1:-1;
      const segment=wallSegment(a,b,side,(first===0||k===curve.length-1)?spacing:0);
      if(segment)walls.push(segment);
      first=k;
    }
  }
  return walls;
}

export function associations(poses,links,walls,sigma,priorSd){
  const gate=3*Math.hypot(sigma,Math.SQRT2*priorSd);
  const rows=[];
  for(const {i,j,paths} of links){
    if(!paths.length)continue;
    const hits=[];
    for(const wall of walls){
      const hit=reflectedPath(poses[i],poses[j],wall);
      if(hit)hits.push({...hit,wall});
    }
    // Adjacent tangent segments can represent the same specular point.
    hits.sort((a,b)=>a.length-b.length);
    const resolved=[];
    for(const hit of hits)if(!resolved.length||hit.length-resolved.at(-1).length>sigma)resolved.push(hit);
    const pairs=[];
    for(const hit of resolved)for(const [k,p] of paths.entries()){
      const e=hit.length-p.dHat;
      if(Math.abs(e)<gate)pairs.push({i,j,hit,k,e,abs:Math.abs(e)});
    }
    pairs.sort((a,b)=>a.abs-b.abs);
    const usedEcho=new Set(),usedHit=new Set();
    for(const pair of pairs)if(!usedEcho.has(pair.k)&&!usedHit.has(pair.hit)){
      rows.push(pair);usedEcho.add(pair.k);usedHit.add(pair.hit);
    }
  }
  return rows;
}

function conditionalRank(information){
  const a=information.map(row=>row.slice()),n=a.length;
  const threshold=Math.max(1,...a.map((row,i)=>Math.abs(row[i])))*1e-7;
  let rank=0;
  for(let col=0;col<n&&rank<n;col++){
    let pivot=rank;
    for(let k=rank+1;k<n;k++)if(Math.abs(a[k][col])>Math.abs(a[pivot][col]))pivot=k;
    if(Math.abs(a[pivot][col])<=threshold)continue;
    [a[rank],a[pivot]]=[a[pivot],a[rank]];
    for(let k=rank+1;k<n;k++){
      const w=a[k][col]/a[rank][col];for(let j=col;j<n;j++)a[k][j]-=w*a[rank][j];
    }
    rank++;
  }
  return rank;
}

// Robust damped MAP update about a learned or causal continuity proposal.
// Holding an association fixed during line search prevents a candidate from
// lowering its score by losing inconvenient returns. The next pass reassociates.
function register(proposal,links,walls,sigma,priorSd,poseSteps){
  let poses=proposal,count=0,rank=0;
  const n=poses.length*2,priorWeight=1/(priorSd*priorSd);
  for(let iteration=0;iteration<poseSteps;iteration++){
    const rows=associations(poses,links,walls,sigma,priorSd);
    if(!rows.length)break;
    const h=matrix(n),b=Array(n).fill(0);
    for(const {i,j,hit,e} of rows){
      const ids=[2*i,2*i+1,2*j,2*j+1],v=[...hit.ga,...hit.gb],w=1/(sigma*sigma*Math.hypot(1,e/sigma));
      for(let k=0;k<4;k++){
        b[ids[k]]-=w*v[k]*e;
        for(let l=0;l<4;l++)h[ids[k]][ids[l]]+=w*v[k]*v[l];
      }
    }
    count=rows.length;rank=conditionalRank(h);
    for(let k=0;k<n;k++){
      h[k][k]+=priorWeight;
      b[k]-=priorWeight*(poses[k>>1][k%2]-proposal[k>>1][k%2]);
    }
    const delta=solve(h,b);
    if(Math.max(...delta.map(Math.abs))<1e-4)break;
    const objective=pos=>{
      let score=0;
      for(const p of rows){
        const pred=reflectedPath(pos[p.i],pos[p.j],p.hit.wall);
        if(!pred)return Infinity;
        score+=Math.hypot(1,(pred.length-(p.hit.length-p.e))/sigma)-1;
      }
      for(let i=0;i<pos.length;i++)score+=.5*priorWeight*distance(pos[i],proposal[i])**2;
      return score;
    };
    const old=objective(poses);let accepted=false;
    for(const step of [1,.5,.25]){
      const next=poses.map(([x,y],i)=>[x+step*delta[2*i],y+step*delta[2*i+1]]);
      if(objective(next)<old-1e-9){poses=next;accepted=true;break;}
    }
    if(!accepted)break;
  }
  return {poses,count,rank};
}

export function readEchoLinks(configs,n){
  if(!Array.isArray(configs))throw new RangeError('Invalid measured echo pairs');
  const ids=new Set();
  return Array.from(configs,config=>{
    if(!config)throw new RangeError('Invalid measured echo pair');
    const {i,j,paths}=config;
    const a=Math.min(i,j)-1,b=Math.max(i,j)-1,id=a*n+b;
    if(!Number.isInteger(i)||!Number.isInteger(j)||a<0||a>=b||b>=n||ids.has(id)||!Array.isArray(paths)||
        !Array.from(paths).every(p=>p&&Number.isFinite(p.dHat)&&(p.sigmaD===undefined||(Number.isFinite(p.sigmaD)&&p.sigmaD>=0))))throw new RangeError('Invalid measured echo pair');
    ids.add(id);
    return {i:a,j:b,paths:paths.map(p=>({dHat:p.dHat})).sort((u,v)=>u.dHat-v.dHat)};
  }).sort((a,b)=>a.i-b.i||a.j-b.j);
}

/**
 * Online pair echoes -> world poses[V][2] and wall polylines (m). Survey once
 * at t=1. Inputs after that are unordered one-way reflected lengths per pair.
 * Conditional on the last estimated wall, a local robust pose solve costs
 * O(P S R log(S R)+V³), for P pairs, S segments, R returns per pair.
 * The existing EchoSpline holds prefix observations and refits on map updates.
 * No receiver displacement, speed, control or external pose enters the solver.
 */
export class EchoOnlySlam{
  constructor({vehicles,initializer=spatialInitializer,spacing=2,support,mapStride=8,finalT,sigmaD=.4,
    stationaryCandidates,posePredictor,clearanceProposal,priorSd=.5,poseSteps=2,mapMode='spline',motionMemory=.75,upperGauge=false,wallSide}={}){
    if(!Number.isFinite(motionMemory)||motionMemory<0||motionMemory>1)throw new RangeError('Invalid motion memory');
    if(!Number.isInteger(vehicles)||vehicles<2||vehicles>20||!Number.isInteger(mapStride)||mapStride<1||
       !Number.isInteger(poseSteps)||poseSteps<0||poseSteps>4||!(sigmaD>=0&&Number.isFinite(sigmaD))||!(priorSd>0&&Number.isFinite(priorSd)))throw new RangeError('Invalid echo-only SLAM settings');
    this.n=vehicles;this.stride=mapStride;this.finalT=finalT;this.sigma=Math.max(.05,sigmaD);this.spacing=spacing;
    this.localMap=mapMode==='local'?new EchoTangentMap():null;
    this.motionMemory=motionMemory;this.clearanceProposal=clearanceProposal;
    this.priorSd=priorSd;this.poseSteps=poseSteps;this.useDirectRanges=false;this.predict=posePredictor;
    // Selecting the wall side alone preserves EchoSpline's fit and measured support.
    this.options={upper:false,side:wallSide??(upperGauge?'upper':undefined),initializer,spacing,support,stationaryCandidates};
    this.spline=new EchoSpline(this.options);this.report={curves:[]};this.walls=[];this.t=0;this.mapAmbiguous=false;
  }
  initializeReflectors(poses,links){
    const planes=initialReflectors(poses,links,this.sigma);
    const initial=this.localMap?localReflectors(poses,links,this.sigma,planes):planes;
    this.walls=initial.map(w=>({...w,lo:w.lo-this.spacing,hi:w.hi+this.spacing}));
    this.report={curves:initial.map(initialCurve).filter(line=>line.length)};
    this.localMap?.observe(initial,true);
    this.mapAmbiguous=planes.length>1;
    return this.report.curves.length>0;
  }
  step(wire,constrainPoses,ranges=[],mapObservation){
    const {t,configs}=wire;
    if(t!==this.t+1||!Array.isArray(configs))throw new RangeError('Expected consecutive echo-only packets');
    const starts=wire.slamKnownStarts;
    if(t===1&&(!Array.isArray(starts)||starts.length!==this.n||!Array.from(starts).every(finitePoint))||
       t>1&&starts!==undefined)throw new RangeError('All surveyed starts are accepted once at snapshot 1');
    const links=readEchoLinks(configs,this.n);
    let initialized=false;
    if(t===1){
      this.starts=copy(starts);this.poses=copy(starts);this.velocity=starts.map(()=>[0,0]);
      this.predictor=this.predict?.(copy(starts));
      initialized=this.initializeReflectors(starts,links);
    }
    const predicted=this.predictor?.step(links),observed=new Set();
    for(const link of links)if(link.paths.length){observed.add(link.i);observed.add(link.j);}
    const previous=this.poses;
    const geometry=this.clearanceProposal?.(previous,this.walls,links,ranges,this.sigma,this.priorSd);
    let registration={poses:previous,count:0,rank:0};
    if(t>1&&observed.size){
      const proposal=geometry?.poses??previous.map((p,i)=>{
        if(!observed.has(i))return p;
        if(predicted&&finitePoint(predicted[i]))return predicted[i].slice();
        return p.map((v,k)=>v+this.motionMemory*this.velocity[i][k]);
      });
      registration=register(proposal,links,this.walls,this.sigma,this.priorSd,this.poseSteps);
      this.poses=registration.poses;
    }
    if(constrainPoses){
      const constrained=constrainPoses(copy(this.poses));
      if(!Array.isArray(constrained)||constrained.length!==this.n||!Array.from(constrained).every(finitePoint))
        throw new RangeError('Invalid range-constrained poses');
      this.poses=copy(constrained);
    }
    if(this.wallMatcher)this.poses=this.wallMatcher.register(this.poses,links);
    // A sparse startup packet may have fewer than three usable pairs. Retry
    // only on the current estimated formation, without reusing the survey.
    if(geometry&&t>1&&!this.walls.length)initialized=this.initializeReflectors(this.poses,links);
    this.velocity=this.poses.map((p,i)=>p.map((v,k)=>t>1&&(observed.has(i)||constrainPoses)?v-previous[i][k]:0));
    const observation={t,configs:links.map(({i,j,paths})=>({i:i+1,j:j+1,pHat_i:this.poses[i],pHat_j:this.poses[j],paths}))};
    this.spline.observe(observation);
    mapObservation?.(observation);
    const update=observed.size>0&&t>=5&&(t===5||t===this.finalT||(t-5)%this.stride===0);
    if(update){
      const {wall,ambiguous}=estimateSlamWall(this.spline,this.sigma);
      if(this.localMap){
        this.localMap.observe(localReflectors(this.poses,links,this.sigma));
        wall.curves=completeTangentMap(this.localMap.curves(this.sigma),wall.curves,this.poses);
      }
      if(wall.curves.some(curve=>curve.length>1)){
        this.report=wall;this.mapAmbiguous=!!ambiguous;
        // Inferred spans are for reporting only, never a new pose constraint.
        this.walls=curveReflectors(wall.supportedCurves??wall.curves,this.poses,this.spacing);
      }
    }
    // The physical spline remains an independent registration input. The
    // accumulated ellipse envelope is the reported map when supported.
    const matched=this.wallMatcher?.curves();
    this.t=t;
    return {estimatedPoses:copy(this.poses),knownStartsWorld:copy(this.starts),anchorWorld:this.starts[0].slice(),
      ...(matched?.length?{curves:matched}:this.report),candidates:[],mapUpdated:!!matched?.length||initialized||update,ambiguous:this.mapAmbiguous,
      poseEvidence:{matchedEchoes:registration.count,conditionalRank:registration.rank,poseDimensions:2*this.n,
        ...(geometry?{clearanceUpdates:geometry.count}:{}),
        observedVehicles:observed.size,priorOnly:t>1&&!registration.count&&!geometry?.count}};
  }
}
