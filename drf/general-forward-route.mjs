import {createRng} from './rng.mjs';
import {twoLayerWallBounds} from './wall.mjs';

export const GENERAL_FORWARD_ROUTE='slam-general-forward';
export const GENERAL_FORWARD_FAMILIES=Object.freeze(['harmonic','waypoint','pulse','chirp']);
export const generalForwardFamily=seed=>GENERAL_FORWARD_FAMILIES[Math.floor(createRng(seed,'general route family').uniform()*4)];
const uniform=(rng,lo,hi)=>lo+(hi-lo)*rng.uniform();
const tau=2*Math.PI, last=99, grid=198;

// Each lateral law is bounded by one, so an upper-wall clearance is known before rejection.
function waveform(rng,family){
  const p=uniform(rng,0,tau),q=uniform(rng,0,tau),cycle=uniform(rng,.55,1.4);
  if(family==='harmonic'){
    const higher=uniform(rng,1.35,2.9),mix=uniform(rng,.15,.45);
    return u=>(1-mix)*Math.sin(p+tau*cycle*u)+mix*Math.sin(q+tau*higher*u);
  }
  if(family==='waypoint'){
    const k=3+Math.floor(3*rng.uniform()),ys=Array.from({length:k+1},()=>uniform(rng,-1,1));
    return u=>{const s=Math.max(0,Math.min(k,k*u)),i=Math.min(k-1,Math.floor(s)),v=s-i;return ys[i]+(ys[i+1]-ys[i])*v*v*(3-2*v);};
  }
  if(family==='pulse'){
    const a=uniform(rng,.08,.45),b=uniform(rng,.55,.92),width=uniform(rng,.10,.27),sign=rng.uniform()<.5?-1:1;
    return u=>sign*(Math.exp(-(((u-a)/width)**2))-Math.exp(-(((u-b)/(1.2*width))**2)));
  }
  const rate=uniform(rng,.18,.9),sweep=uniform(rng,.65,1.9);
  return u=>.78*Math.sin(p+tau*(rate*u+sweep*u*u))+.22*Math.cos(q+tau*cycle*u);
}

// Positive piecewise-linear speeds; analytically integrate within each half-snapshot interval.
function pace(rng,family){
  const wave=waveform(rng,family),amplitude=uniform(rng,.22,.72);
  const speed=Array.from({length:grid+1},(_,i)=>1+amplitude*wave(i/grid));
  const sum=[0];for(let i=0;i<grid;i++)sum.push(sum[i]+(speed[i]+speed[i+1])/2);
  return t=>{const s=2*t,i=Math.min(grid-1,Math.floor(s)),v=s-i;return (sum[i]+speed[i]*v+(speed[i+1]-speed[i])*v*v/2)/sum[grid];};
}

/** Truth-only plan for 100 snapshots, 3/10-car prefixes of one collision-checked fleet.
 * Times are zero-based, positions are world metres. Shape and pace vary separately by car.
 * A cap bounds rejection work O(attempts * vehicles² * snapshots); no plan reaches a receiver.
 */
export function createGeneralForwardRoute(seed,wallModel,{family=generalForwardFamily(seed)}={}){
  if(!GENERAL_FORWARD_FAMILIES.includes(family)||wallModel.wallSide!=='upper')throw new RangeError('General routes require an upper wall and a supported motion family');
  const r=createRng(seed,'general forward fleet',family),wallMin=twoLayerWallBounds(wallModel).wallRanges[1][0];
  const commonShape=waveform(r,family),commonPace=pace(r,family);
  const amp=uniform(r,2,6.5),coherence=uniform(r,.36,.86),speedShare=uniform(r,.60,.88);
  const centreY=Math.min(uniform(r,-5,2),wallMin-2-7-amp);
  const entrance=wallModel.driveFromEntrance===true;
  const startCentre=entrance?uniform(r,2.55,3.45):uniform(r,7,13),paths=[],samples=[];
  for(let car=0;car<10;car++){
    for(let attempt=0;attempt<1200;attempt++){
      const v=createRng(seed,'general forward car',family,car,attempt);
      const x0=startCentre+(entrance?uniform(v,-2.5,2.5):uniform(v,-5.5,5.5));
      const finish=wallModel.L+(entrance?uniform(v,-5.95,-.05):uniform(v,-5.5,5.5));
      const y0=centreY+uniform(v,-7,7),lateral=waveform(v,family),timing=pace(v,family);
      const at=t=>{
        const u=speedShare*commonPace(t)+(1-speedShare)*timing(t),x=x0+(finish-x0)*u;
        return [x,y0+amp*(coherence*commonShape(u)+(1-coherence)*lateral(u))];
      };
      const points=Array.from({length:grid+1},(_,i)=>at(i/2));
      if(samples.some(other=>other.some(([x,y],i)=>(x-points[i][0])**2+(y-points[i][1])**2<1.2**2)))continue;
      samples.push(points);paths.push(at);break;
    }
    if(paths.length<=car){
      if(!entrance)throw Error('Could not generate ten separated general forward tracks');
      // At narrow endpoints, greedy packing can strand the last car. Use four
      // shuffled lanes and three columns; common +x motion preserves their
      // separation while each lane has its own bounded lateral perturbation.
      const spare=createRng(seed,'general packed entrance',family);
      const slots=Array.from({length:12},(_,i)=>i);
      for(let i=slots.length-1;i>0;i--){const j=Math.floor(spare.uniform()*(i+1));[slots[i],slots[j]]=[slots[j],slots[i]];}
      const start=uniform(spare,.15,1.4),end=uniform(spare,94.1,95.4);
      paths.length=0;
      for(const slot of slots.slice(0,10)){
        const col=Math.floor(slot/4)*1.9,lane=(slot%4-1.5)*2.3,phase=uniform(spare,0,tau);
        paths.push(t=>{
          const u=commonPace(t);
          return [start+col+(end-start)*u,centreY+lane+amp*commonShape(u)+.15*Math.sin(phase+tau*u)];
        });
      }
      break;
    }
  }
  const first=paths[0](0),next=paths[0](.00001);
  return {family,headingRad:Math.atan2(next[1]-first[1],next[0]-first[0]),minVehicleClearance:wallMin-(centreY+7+amp),
    posesAt(t,n){
      if(!Number.isFinite(t)||t<0||t>last||!Number.isInteger(n)||n<1||n>10)throw new RangeError('Unsupported route time or vehicle count');
      return paths.slice(0,n).map(at=>at(t));
    }};
}
