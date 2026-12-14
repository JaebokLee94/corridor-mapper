import {EchoOnlySlam,readEchoLinks,initialReflectors} from './slam-echo-only.mjs?v=20261214-drive&geom=2&spans=1';
import {rangeShape} from './slam-direct-ranges.mjs';
import {solve} from './pspt-math.mjs';

export function readRanges(readings, n, defaultSd) {
  if (!Array.isArray(readings)) throw new TypeError('Expected direct range measurements');
  const seen = new Set();
  return readings.map(({i,j,dHat,sigmaD=defaultSd}) => {
    const a=Math.min(i,j)-1, b=Math.max(i,j)-1, key=a*n+b;
    if (!Number.isInteger(a)||!Number.isInteger(b)||a<0||a>=b||b>=n||seen.has(key)||
        !Number.isFinite(dHat)||!Number.isFinite(sigmaD)||sigmaD<0) throw new RangeError('Invalid or repeated direct vehicle range');
    seen.add(key);
    return {i:a,j:b,dHat,weight:1/Math.max(.0001,sigmaD*sigmaD)};
  });
}

// A connected graph gives a provisional embedding. Partial distances may leave
// internal flexes as well as the usual orientation/reflection ambiguity.
// Use shortest paths for missing edges only to initialize the geometry. Only
// real observations enter the subsequent weighted least-squares updates.
function geometrySeed(n, ranges) {
  const d=Array.from({length:n},(_,i)=>Array.from({length:n},(_,j)=>i===j?0:Infinity));
  for (const {i,j,dHat} of ranges) d[i][j]=d[j][i]=Math.max(0,dHat);
  for (let k=0;k<n;k++) for(let i=0;i<n;i++) for(let j=i+1;j<n;j++)
    d[i][j]=d[j][i]=Math.min(d[i][j],d[i][k]+d[k][j]);
  if (d[0].some(v=>!Number.isFinite(v))) return null;
  const directRanges=[];
  for(let i=0;i<n;i++)for(let j=i+1;j<n;j++)directRanges.push({i,j,dHat:d[i][j],weight:1});
  const zero=d.map(()=>[0,0]);
  return rangeShape([{moves:zero,directRanges}],n)??zero;
}

function rangeLoss(points,prior,ranges,precision){
  let loss=0;
  for(const {i,j,dHat,weight} of ranges)loss+=weight*(Math.hypot(points[i][0]-points[j][0],points[i][1]-points[j][1])-dHat)**2;
  for(let i=0;i<prior.length;i++)loss+=(precision[i]??precision)*((points[i][0]-prior[i][0])**2+(points[i][1]-prior[i][1])**2);
  return loss;
}

// Minimize sum w_ij (|p_i-p_j|-d_ij)^2 plus a quadratic penalty around
// the current echo-based pose proposal. Pair ranges alone leave translation free.
// Poses [V,2] and lengths are in metres. O(V³ + E) per Gauss–Newton iteration.
// Optional fixed sites follow the moving vehicles in the range indices. They
// contribute residuals but add no variables. priorSd is scalar or one value per car.
export function fitDistances(prior, ranges, priorSd, seed=prior, fixed=[], minX=-Infinity) {
  if (!ranges.length) return prior;
  let points=seed.map(p=>p.slice());
  const n=points.length,dim=n*2;
  const precision=prior.map((_,i)=>1/(priorSd[i]??priorSd)**2);
  const cost=proposal=>rangeLoss(fixed.length?proposal.concat(fixed):proposal,prior,ranges,precision);
  for(let iter=0;iter<6;iter++){
    const H=Array.from({length:dim},(_,i)=>Array.from({length:dim},(_,j)=>i===j?precision[i>>1]:0));
    const rhs=points.flatMap(([x,y],i)=>[precision[i]*(prior[i][0]-x),precision[i]*(prior[i][1]-y)]);
    for(const {i,j,dHat,weight} of ranges){
      const other=j<n?points[j]:fixed[j-n];
      const dx=points[i][0]-other[0],dy=points[i][1]-other[1],r=Math.hypot(dx,dy);
      if(r<1e-9)continue;
      const jac=[[2*i,dx/r],[2*i+1,dy/r]];
      if(j<n)jac.push([2*j,-dx/r],[2*j+1,-dy/r]);
      for(const [k,u] of jac){
        rhs[k]-=weight*(r-dHat)*u;
        for(const [l,v] of jac) H[k][l]+=weight*u*v;
      }
    }
    const delta=solve(H,rhs);
    if(Math.max(...delta.map(Math.abs))<1e-6)break;
    const current=cost(points);
    let accepted=false;
    for(const scale of [1,.5,.25,.125]){
      // Project onto the surveyed half-plane before evaluating the trial loss.
      const trial=points.map((p,i)=>[Math.max(minX,p[0]+scale*delta[2*i]),p[1]+scale*delta[2*i+1]]);
      if(cost(trial)<current){points=trial;accepted=true;break;}
    }
    if(!accepted)break;
  }
  return points;
}

// Choose a gauge for the range-derived shape by orthogonal Procrustes about
// the surveyed vehicle. Both mirror images are feasible from direct distances.
function orientShape(shape, predicted, origin=predicted[0], start=1) {
  let best=shape,minimum=Infinity;
  for(const flip of [1,-1]){
    let c=0,s=0;
    for(let i=start;i<shape.length;i++){
      const [x,y]=shape[i],u=predicted[i][0]-origin[0],v=predicted[i][1]-origin[1];
      c+=x*u+flip*y*v;s+=x*v-flip*y*u;
    }
    const angle=Math.atan2(s,c),cos=Math.cos(angle),sin=Math.sin(angle);
    const trial=shape.map(([x,y])=>[cos*x-sin*y*flip,sin*x+cos*y*flip]);
    const error=trial.reduce((sum,[x,y],i)=>sum+(x-predicted[i][0]+origin[0])**2+(y-predicted[i][1]+origin[1])**2,0);
    if(error<minimum){minimum=error;best=trial;}
  }
  return best;
}

// After incomplete ranges, a collinear provisional embedding can have a zero
// transverse Jacobian even after a noncollinear triangle becomes measurable.
export function recoverRangeShape(prior,ranges,priorSd){
  const local=fitDistances(prior,ranges,priorSd);
  const shape=geometrySeed(prior.length,ranges);
  if(!shape)return local;
  const center=points=>[0,1].map(k=>points.reduce((sum,p)=>sum+p[k],0)/points.length);
  const target=center(prior),source=center(shape);
  const centered=shape.map(p=>[p[0]-source[0],p[1]-source[1]]);
  const oriented=orientShape(centered,prior,target,0);
  const seed=oriented.map(p=>[p[0]+target[0],p[1]+target[1]]);
  const alternative=fitDistances(prior,ranges,priorSd,seed),precision=1/(priorSd*priorSd);
  return rangeLoss(alternative,prior,ranges,precision)<rangeLoss(local,prior,ranges,precision)?alternative:local;
}

// The training corridors have a preferred wall orientation. A single anchor
// cannot measure that orientation. Optionally regularize the gauge using the
// first observed reflector normal, and select handedness using the learned
// relative layout. The lower-wall hypothesis is available in the unsigned mode.
function regularizeOrientation(points,links,sd,predicted,mode){
  const [wall]=initialReflectors(points,links,Math.max(.05,sd));
  if(!wall)return points;
  let best=points,min=Infinity;
  const factor=mode==='soft'?.55:1;
  for(const flip of [1,-1])for(const sign of mode==='axis'?[1,-1]:[1]){
    const [nx,ny]=wall.n,turn=sign*Math.PI/2-Math.atan2(ny,flip*nx);
    const angle=factor*Math.atan2(Math.sin(turn),Math.cos(turn)),c=Math.cos(angle),s=Math.sin(angle);
    const trial=points.map(([x,y])=>[c*flip*x-s*y,s*flip*x+c*y]);
    const loss=trial.reduce((v,[x,y],i)=>v+(x-predicted[i][0]+predicted[0][0])**2+(y-predicted[i][1]+predicted[0][1])**2,0);
    if(loss<min){min=loss;best=trial;}
  }
  return best;
}

// Map the first measured normal to +y about V1. The first sensor with a
// nonzero tangent coordinate fixes the arbitrary mirror sign, not a heading.
function upperWallFrame(points,links,sd){
  const [wall]=initialReflectors(points,links,Math.max(.05,sd));
  if(!wall)return points;
  const [nx,ny]=wall.n,[x0,y0]=points[0];
  const local=points.map(([x,y])=>[ny*(x-x0)-nx*(y-y0),nx*(x-x0)+ny*(y-y0)]);
  if(local.find(([x])=>Math.abs(x)>1e-8)?.[0]<0)for(const p of local)p[0]*=-1;
  return local;
}

// One surveyed world point fixes translation at t=1. The fitted wall and all
// inferred vehicle positions share an arbitrary orientation and handedness.
export class RangeOnlySlam {
  constructor(options={}) {
    this.n=options.vehicles;
    this.directPredictor=options.directPredictor;
    this.rangeTracking=options.rangeTracking??false;
    this.gaugePrior=options.gaugePrior;
    this.upperGauge=options.upperGauge;
    this.lower=options.wallSide==='lower';
    this.tracks=new Map();
    this.rangePriorSd=options.rangePriorSd??1;
    this.echo=new EchoOnlySlam({...options,posePredictor:options.directPredictor?
      ()=>({step:()=>this.proposal}):options.posePredictor});
    this.sd=options.sigmaD??.4;
    this.finalT=options.finalT;
    this.useDirectRanges=true;
    this.t=0;
  }
  step(wire) {
    if(wire.t!==this.t+1)throw new RangeError('Expected consecutive direct-range packets');
    const links=readEchoLinks(wire.configs,this.n);
    let ranges=readRanges(wire.slamDirectRanges??[],this.n,this.sd);
    const anchor=wire.t===1?wire.slamAnchorStart:this.anchor;
    if(!Array.isArray(anchor)||anchor.length!==2||!Array.from(anchor).every(Number.isFinite)||
       (wire.t>1&&wire.slamAnchorStart!==undefined))throw new RangeError('V1 requires a single surveyed anchor at snapshot 1');
    if(this.rangeTracking){
      // Constant-rate prediction for each measured baseline. Submetre direct
      // range jitter should not rotate the fleet geometry between snapshots.
      ranges=ranges.map(r=>{
        const key=r.i*this.n+r.j,prev=this.tracks.get(key);
        if(!prev||prev.t!==wire.t-1){this.tracks.set(key,{d:r.dHat,v:0,t:wire.t});return r;}
        const pred=prev.d+prev.v,innovation=r.dHat-pred;
        const d=pred+.55*innovation,v=prev.v+.13*innovation;
        this.tracks.set(key,{d,v,t:wire.t});
        return {...r,dHat:d};
      });
    }
    const localT=this.echo.t+1, packet={t:localT,configs:wire.configs};
    const complete=ranges.length===this.n*(this.n-1)/2;
    const heard=new Set();
    for(const {i,j,paths} of links)if(paths.length){heard.add(i);heard.add(j);}
    for(const {i,j} of ranges){heard.add(i);heard.add(j);}
    if(localT===1){
      const shape=geometrySeed(this.n,ranges);
      if(!shape || wire.t>1){
        // A survey at t=1 cannot register an independently recovered later
        // range graph to the world. Only its V1-relative shape is measurable.
        let relativePoses=[];
        if(shape && complete){
          const fit=fitDistances(shape,ranges,100);
          relativePoses=fit.map(p=>[p[0]-fit[0][0],p[1]-fit[0][1]]);
        }
        this.anchor=anchor.slice(); this.t=wire.t;
        return {curves:[],candidates:[],posePopulation:'all',estimatedPoses:wire.t===1?[anchor.slice()]:[],relativePoses,
          anchorWorld:anchor.slice(),mapUpdated:false,ambiguous:true,poseEvidence:{directRangeCount:ranges.length,observedVehicles:heard.size,
            waitingForConnectedRangeGraph:!shape,delayedInitialization:wire.t>1,unresolvedOrientation:true,worldFrameRegistered:false}};
      }
      this.motion=this.directPredictor?.(this.n,anchor.slice());
      this.proposal=this.motion?.step(wire.configs,wire.slamDirectRanges??[]);
      this.rawProposal=this.proposal;
      const fit=fitDistances(shape,ranges,100);
      let relative=this.proposal?orientShape(fit.map(p=>[p[0]-fit[0][0],p[1]-fit[0][1]]),this.proposal):fit;
      if(this.proposal && this.gaugePrior)relative=regularizeOrientation(relative,links,this.sd,this.proposal,this.gaugePrior);
      if(this.upperGauge){
        relative=upperWallFrame(relative,links,this.sd);
        if(this.lower)relative=relative.map(([x,y])=>[x,-y]);
      }
      packet.slamKnownStarts=relative.map(p=>[anchor[0]+p[0]-relative[0][0],anchor[1]+p[1]-relative[0][1]]);
    }else if(this.motion && (ranges.length||wire.configs.some(c=>c.paths.length))){
      const predicted=this.motion.step(wire.configs,wire.slamDirectRanges??[]);
      if(this.rangeTracking && this.rawProposal){
        // Apply the inferred motion to the previously range-constrained shape.
        // A weak absolute pull corrects accumulated drift in the learned gauge.
        this.proposal=predicted.map((p,i)=>p.map((v,d)=>v+.92*(this.echo.poses[i][d]-this.rawProposal[i][d])));
      }else this.proposal=predicted;
      this.rawProposal=predicted;
    }
    this.echo.finalT=this.finalT===undefined?undefined:this.finalT-(wire.t-localT);
    const fit=this.incompleteRanges && complete?recoverRangeShape:fitDistances;
    const update=localT===1?undefined:poses=>fit(poses,ranges,this.rangePriorSd);
    const {knownStartsWorld,...result}=this.echo.step(packet,update,ranges);
    this.t=wire.t; this.anchor=anchor.slice();this.incompleteRanges=!complete;
    return {...result,posePopulation:'all',anchorWorld:anchor.slice(),ambiguous:true,poseEvidence:{...result.poseEvidence,
      directRangeCount:ranges.length,observedVehicles:heard.size,echoOnlyPrior:result.poseEvidence.priorOnly,
      priorOnly:result.poseEvidence.priorOnly && !ranges.length,unresolvedOrientation:true,delayedInitialization:false}};
  }
}
