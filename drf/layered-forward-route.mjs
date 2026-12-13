import {fleetMotionRevision,closeFleetMotionRevision,previousCloseFleetRevision,usesSpacedFleet} from './paper-preset.mjs?v=20261214-register';
import {createRng} from './rng.mjs';
import {evaluateCentre,evaluateUniformCubic,evaluateWall,twoLayerWallBounds} from './wall.mjs';
import {upperRouteRevision} from './upper-route-revision.mjs?v=20261207-spaced-fit';

const plans=new WeakMap(), tau=2*Math.PI, horizon=99;
const draw=(rng,lo,hi)=>lo+(hi-lo)*rng.uniform();
const maxSlope=c=>c?c.coefficients.slice(1).reduce((m,a,i)=>Math.max(m,Math.abs(a-c.coefficients[i])/c.spacing),0):0;

function makePlan(model){
 const rng=createRng(model.seed,'layered-forward-fleet-v1');
 const slots=Array.from({length:21},(_,i)=>i);
 for(let i=slots.length-1;i>0;i--){const j=Math.floor(rng.uniform()*(i+1));[slots[i],slots[j]]=[slots[j],slots[i]];}
 // Integrate a positive scene-specific speed law exactly. Continuing that
 // integral after t=100 also keeps 120-frame runs moving through the exit.
 const waves=[[draw(rng,.23,.38),draw(rng,.55,1.4)*tau,draw(rng,0,tau)],
              [draw(rng,.06,.13),draw(rng,1.4,2.8)*tau,draw(rng,0,tau)]];
 const integral=u=>waves.reduce((v,[a,w,p])=>v+a*(Math.cos(p)-Math.cos(p+w*u))/w,u);
 const norm=integral(1), entrance=draw(rng,.8,3.2),exit=model.L-draw(rng,1.2,3.8);
 const gaps=Array.from({length:6},()=>[draw(rng,2.05,2.38),draw(rng,.14,.24),draw(rng,.45,1.05)*tau,draw(rng,0,tau)]);
 // Along a uniform cubic, the derivative is a convex combination of the
 // divided control-point differences. This bound keeps adjacent lanes apart
 // even on steep centreline sections with unequal longitudinal offsets.
 const slope=model.m?(maxSlope(model.m[0])+maxSlope(model.m[1])+maxSlope(model.d[0])+maxSlope(model.d[1]))/2:maxSlope(model.mu);
 const jitter=Math.min(.28,.06/Math.max(.001,slope));
 const cars=slots.slice(0,20).map(slot=>{
  const r=createRng(model.seed,'layered-forward-car-v1',slot);
  return {col:Math.floor(slot/3),lane:slot%3-1,ax:draw(r,.4,1)*jitter,wx:draw(r,.6,2.5)*tau,px:draw(r,0,tau),
   ay:draw(r,.035,.075),wy:draw(r,.6,2.1)*tau,py:draw(r,0,tau),bias:draw(r,-.035,.035)};
 });
 const bends=Array.from({length:7},()=>[draw(rng,.13,.24),draw(rng,.55,1.9)*tau,draw(rng,0,tau)]);
 return {cars,gaps,bends,entrance,exit,integral,norm,phase:draw(rng,0,tau),cycles:draw(rng,.55,1.8)*tau};
}

// Five columns by four lanes fit all 20 cars in the surveyed entrance band.
// Spatial columns keep separated even when the centreline changes rapidly.
function entrancePlan(model){
 const rng=createRng(model.seed,'layered-entrance-fleet-v1');
 const slots=Array.from({length:20},(_,i)=>i);
 for(let i=19;i>0;i--){const j=Math.floor(rng.uniform()*(i+1));[slots[i],slots[j]]=[slots[j],slots[i]];}
 const waves=Array.from({length:3},(_,i)=>[draw(rng,.06,.19),draw(rng,.45+i,1.18+i)*tau,draw(rng,0,tau)]);
 const distance=u=>waves.reduce((v,[a,w,p])=>v+a*(Math.cos(p)-Math.cos(p+w*u))/w,u);
 const speedNorm=distance(1),start=draw(rng,.2,.65),end=model.L-draw(rng,6.55,6.93);
 const spacing=Array.from({length:4},()=>[draw(rng,1.29,1.36),draw(rng,.015,.047),draw(rng,.5,1.8)*tau,draw(rng,0,tau)]);
 const slope=model.m?(maxSlope(model.m[0])+maxSlope(model.m[1])+maxSlope(model.d[0])+maxSlope(model.d[1]))/2:maxSlope(model.mu);
 const jitter=Math.min(.025,.006/Math.max(.001,slope));
 const columns=Array.from({length:5},()=>[draw(rng,.025,.042),draw(rng,.5,1.65)*tau,draw(rng,0,tau)]);
 const cars=slots.map(slot=>{
  const r=createRng(model.seed,'layered-entrance-car-v1',slot);
  return {col:Math.floor(slot/4),lane:slot%4-1.5,dx:draw(r,.3,1)*jitter,wx:draw(r,.5,2.1)*tau,px:draw(r,0,tau),
   dy:draw(r,.002,.007),wy:draw(r,.5,1.85)*tau,py:draw(r,0,tau),bias:draw(r,-.006,.006)};
 });
 // In nearly flat, tightly spaced formations, test adjacent-column x gaps
 // over the entire drive with a derivative bound between samples. All other
 // plans already have more than 1.2 m horizontal separation by construction.
 for(const a of cars)for(const b of cars)if(b.col===a.col+1){
  const [space,amp,w,ph]=spacing[a.col];
  if(space-amp-a.dx-b.dx>=1.2)continue;
  const delta=(1+.25/horizon)/512,margin=.5*delta*(amp*w+a.dx*a.wx+b.dx*b.wx);
  for(let j=0;j<=512;j++){
   const u=j*delta,gap=space+amp*Math.sin(w*u+ph)+b.dx*Math.sin(b.wx*u+b.px)-a.dx*Math.sin(a.wx*u+a.px);
   if(gap-margin<1.2){for(const car of cars)car.dx=Math.min(car.dx,.018);break;}
  }
 }
 return {cars,distance,speedNorm,start,end,spacing,columns};
}

function entrancePose(model,t,car,straight){
 let p=entrancePlans.get(model);if(!p){p=entrancePlan(model);entrancePlans.set(model,p);}
 // Smoothly ease out after frame 100, without changing the first 100 poses.
 const extra=Math.max(0,t-100),u=(Math.min(t,100)-1+extra/(1+4*extra))/horizon,a=p.cars[car];
 // Centre the staggered formation near -10 and L+10. Stretch the
 // integrated travel, keeping the physical gaps between columns.
 const start=model.drivePastEnds?(model.wallSide==='both'?-14.5:-12.65):p.start;
 const end=model.drivePastEnds?model.L+7.35:p.end;
 let x=start+(end-start)*p.distance(u)/p.speedNorm+a.dx*Math.sin(a.wx*u+a.px);
 for(let k=0;k<a.col;k++){const [space,amp,w,ph]=p.spacing[k];x+=space+amp*Math.sin(w*u+ph);}
 // A narrow two-wall passage needs longitudinal room at the entrance.
 // The offset vanishes smoothly by the exit without changing the wall.
 if(model.fleetMotionRevision===fleetMotionRevision && model.wallSide==='both')
  x+=.95*a.col*(1-Math.min(1,u))**2;
 // The open side of a single wall has room for wider lateral lanes.
 const extraSpacing=model.fleetMotionRevision===previousCloseFleetRevision?1.9:2.5;
 const extraLaneOffset=usesSpacedFleet(model.fleetMotionRevision) ? (straight?a.lane-1.5:model.wallSide==='lower'?a.lane+1.5:0)*extraSpacing : 0;
 const lane=1.255*a.lane+a.bias+extraLaneOffset;
 if(straight){
  if(model.wallSide!=='upper')throw new RangeError('The straight layered route requires an upper wall.');
  p.top??=twoLayerWallBounds(model).wallRanges[1][0];
  return [x,p.top-3.05+lane];
 }
 const [amp,w,ph]=p.columns[a.col],y=evaluateCentre(model,Math.max(0,Math.min(x,model.L))).value+(model.routeOffset??0)+lane+amp*Math.sin(w*u+ph)+a.dy*Math.sin(a.wy*u+a.py);
 return [x,y];
}
const entrancePlans=new WeakMap();

// Ground truth only. The archived v3 corridor route takes 60% of the smoothed
// upper-wall variation. The control polygon gives a global slope bound for
// the existing inter-vehicle spacing and wall-clearance calculations.
function vehicleGuide(model,random){
 if(random)return {trend:()=>0,slope:0};
 if(model.routeRevision===upperRouteRevision){
  const intervals=Math.ceil(model.L/7),spacing=model.L/intervals;
  const wall=x=>evaluateWall(model,Math.max(0,Math.min(model.L,x)),1).value;
  const coefficients=Array.from({length:intervals+4},(_,i)=>{
   const x=(i-1)*spacing;
   // Smooth before taking the coarse spline samples so fine wall ripples
   // cannot alias into long turns. These triangular weights sum to 64.
   let total=0;
   for(let j=-7;j<=7;j++)total+=(8-Math.abs(j))*wall(x+j*.5);
   return .6*total/64;
  });
  const curve={origin:0,start:-1,spacing,coefficients};
  return {trend:x=>evaluateUniformCubic(curve,x).value,slope:maxSlope(curve)};
 }
 // Recorded v2 corridor runs used four clipped centreline heights.
 const span=model.L/3,base=evaluateCentre(model,0).value;
 const heights=Array.from({length:4},(_,i)=>Math.max(-4,Math.min(4,
  .55*(evaluateCentre(model,i*span).value-base))));
 const slope=1.875*Math.max(...heights.slice(1).map((h,i)=>Math.abs(h-heights[i])))/span;
 const trend=x=>{
  const i=Math.min(2,Math.floor(x/span)),v=x/span-i;
  return heights[i]+(heights[i+1]-heights[i])*v**3*(10-15*v+6*v*v);
 };
 return {trend,slope};
}
const vehiclePlans=[new WeakMap(),new WeakMap()];
function vehicleUpperPlan(model,random){
 const fleet=createRng(model.seed,'upper-fleet-v2',random);
 const slots=Array.from({length:20},(_,i)=>i);
 for(let i=slots.length-1;i>0;i--){
  const j=Math.floor(fleet.uniform()*(i+1));
  [slots[i],slots[j]]=[slots[j],slots[i]];
 }
 const {trend,slope}=vehicleGuide(model,random);
 const wave=(rng,lo,hi,minCycles,maxCycles)=>({
  amplitude:draw(rng,lo,hi),frequency:tau*draw(rng,minCycles,maxCycles),phase:draw(rng,0,tau)
 });
 const start=draw(fleet,.25,.65),finish=model.L-draw(fleet,6.6,6.85);
 const mixedBends=random && usesSpacedFleet(model.fleetMotionRevision);
 const windingSlots=new Set();
 if(mixedBends){
  const mix=createRng(model.seed,'random-bend-mixture-v1');
  for(const parity of [0,1]){
   const group=slots.filter(slot=>(Math.floor(slot/4)+slot%4)%2===parity);
   const count=3+Math.floor(5*mix.uniform()),offset=Math.floor(group.length*mix.uniform());
   for(let k=0;k<count;k++)windingSlots.add(group[(offset+k)%group.length]);
  }
 }
 const cars=slots.map((slot,id)=>{
  const rng=createRng(model.seed,'upper-car-v2',random,id);
  const col=Math.floor(slot/4),offset=1.47*col;
  const winding=mixedBends?windingSlots.has(slot):undefined;
  return {lane:slot%4,col,start:start+offset+draw(rng,-.1,.1),end:finish+offset+draw(rng,-.1,.1),winding,
   bends:winding ? [wave(rng,3.4,4.4,1.25,1.8),wave(rng,.8,1.25,2.1,3)] :
    [wave(rng,random?1.15:.75,random?1.65:1.25,.65,1.6),wave(rng,.35,.7,1.75,2.9)],
   pace:[wave(rng,.9,1.45,.6,1.5),wave(rng,.25,.45,1.5,2.4)]};
 });
 if(model.fleetMotionRevision===previousCloseFleetRevision)
  return nearWallPlan(model,cars,trend,slope);
 const bendBound=Math.max(...cars.map(car=>car.bends.reduce((sum,w)=>sum+w.amplitude,0)));
 // Allow opposite bends and the maximum guide slope at different x positions.
 const clearance=model.fleetMotionRevision===fleetMotionRevision?2.1:1.21;
 const laneSpacing=2*bendBound+clearance*Math.hypot(1,slope);
 const step=model.L/200;
 let ceiling=Infinity;
 for(let i=0;i<=200;i++){
  const x=i*step;
  ceiling=Math.min(ceiling,evaluateWall(model,x,1).value-trend(x));
 }
 const wallSlope=maxSlope(model.mu)+maxSlope(model.d[1]);
 ceiling-=.5*step*(wallSlope+slope)+bendBound+1.2;
 return {cars,trend,laneSpacing,ceiling};
}
function waveSum(waves,u){
 return waves.reduce((sum,w)=>sum+w.amplitude*Math.sin(w.frequency*u+w.phase),0);
}

// Different columns are always separated in x by at least 1.47 - 2*0.1 m:
// the mid-drive spread (3.9 m per column) exceeds twice the pace-wave bound.
// In each column choose constant y offsets from the actual independent curves.
// The sampled maxima are inflated by a derivative bound, including between frames.
function nearWallPlan(model,cars,trend,guideSlope){
 const intervals=200,step=model.L/intervals;
 const xs=Array.from({length:intervals+1},(_,i)=>i*step);
 const bends=cars.map(car=>xs.map(x=>waveSum(car.bends,x/model.L)));
 const slopes=cars.map(car=>car.bends.reduce((s,w)=>s+w.amplitude*w.frequency/model.L,0));
 const starts=cars.map(car=>trend(car.start)+waveSum(car.bends,car.start/model.L));
 const drops=cars.map(()=>0);
 for(let lane=1;lane<4;lane++)for(const [i,car] of cars.entries()){
  if(car.lane!==lane)continue;
  for(const [j,above] of cars.entries()){
   if(above.lane>=lane)continue;
   if(above.col===car.col && above.lane===lane-1){
    const bendGap=Math.max(...bends[i].map((b,k)=>b-bends[j][k]))+.5*step*(slopes[i]+slopes[j]);
    // A vertical difference of d*sqrt(1+s²) to a graph of slope at most s
    // gives Euclidean clearance d, including points at different x values.
    drops[i]=Math.max(drops[i],drops[j]+bendGap+1.21*Math.hypot(1,guideSlope+slopes[j]));
   }
   const dx=car.start-above.start;
   if(Math.abs(dx)<3.2)
    drops[i]=Math.max(drops[i],drops[j]+starts[i]-starts[j]+Math.sqrt(3.2**2-dx**2));
  }
 }
 for(const [i,car] of cars.entries())car.drop=drops[i];
 const wallSlope=maxSlope(model.mu)+maxSlope(model.d[1]);
 let ceiling=Infinity;
 for(const [k,x] of xs.entries()){
  const top=Math.max(...bends.map((values,i)=>values[k]-drops[i]));
  ceiling=Math.min(ceiling,evaluateWall(model,x,1).value-trend(x)-top);
 }
 // A single scene translation keeps the independent random path shapes and
 // relative formation intact. Vary the closest allowed approach across seeds.
 const margin=draw(createRng(model.seed,'upper-wall-clearance-v2'),1.5,4.5);
 ceiling-=margin+.5*step*(wallSlope+guideSlope+Math.max(...slopes));
 return {cars,trend,ceiling};
}
function vehicleUpperPose(model,t,id,random){
 const cache=vehiclePlans[Number(random)];
 if(!cache.has(model))cache.set(model,vehicleUpperPlan(model,random));
 const plan=cache.get(model),car=plan.cars[id],tail=Math.max(0,t-100);
 const u=(Math.min(t,100)-1+tail/Math.hypot(1,4*tail))/horizon;
 // Independent speed fluctuations vanish at the surveyed entrance and exit.
 // Mid-drive columns spread by 3.9 m per rank, more than twice max pace
 // amplitude. Even the largest derivative of the warp is <53 m per unit u,
 // below the >92 m forward travel, so no vehicle reverses.
 const warp=(car.col-2)*3.9+waveSum(car.pace,u);
 const x=car.start+(car.end-car.start)*u+Math.sin(Math.PI*u)**2*warp;
 const y=plan.ceiling+plan.trend(x)-(car.drop??car.lane*plan.laneSpacing)+waveSum(car.bends,x/model.L);
 return [x,y];
}

const independentPlans=[new WeakMap(),new WeakMap()];
function independentUpperPlan(model,random){
 const rng=createRng(model.seed,'independent-upper-fleet-v1',Number(random));
 const slots=Array.from({length:20},(_,i)=>i);
 for(let i=19;i>0;i--){const j=Math.floor(rng.uniform()*(i+1));[slots[i],slots[j]]=[slots[j],slots[i]];}
 // Cubic B-spline controls are drawn independently of the wall, including its
 // short-scale roughness. A constant vertical displacement then gives clearance.
 const spacing=model.L/(random?9:6),rough=random?4.35:2.8,controls=[draw(rng,-2,2)];
 for(let j=0;j<Math.ceil(model.L/spacing)+4;j++)controls.push(controls.at(-1)+draw(rng,-rough,rough)-.15*Math.tanh(controls.at(-1)));
 // Only the corridor route receives a weak turn cue from three widely separated
 // centre heights. Quintic easing between them has zero endpoint derivatives.
 const macro=[0,0,0];
 if(!random){
  const first=evaluateCentre(model,0).value;
  for(let j=1;j<=2;j++)macro[j]=Math.max(-2,Math.min(2,.18*(evaluateCentre(model,j*model.L/2).value-first)));
 }
 const macroSlope=3.75/model.L*Math.max(Math.abs(macro[1]-macro[0]),Math.abs(macro[2]-macro[1]));
 function axis(x){
  const part=Math.min(1,Math.floor(2*x/model.L)),v=2*x/model.L-part,bend=v**3*(10+v*(-15+6*v));
  const trend=macro[part]+(macro[part+1]-macro[part])*bend;
  const j=Math.floor(x/spacing),u=x/spacing-j,a=controls[j],b=controls[j+1],c=controls[j+2],d=controls[j+3];
  return trend+((1-u)**3*a+(3*u**3-6*u*u+4)*b+(-3*u**3+3*u*u+3*u+1)*c+u**3*d)/6;
 }
 const colStep=Array.from({length:4},()=>draw(rng,1.28,1.34));
 const byLane=Array.from({length:4},()=>({bias:draw(rng,-1.55,1.55),swing:draw(rng,.25,.7),freq:draw(rng,2,5.5),phase:draw(rng,0,tau),
  gaps:colStep.map(()=>[draw(rng,.1,.32),draw(rng,2,5.5),draw(rng,0,tau)])}));
 const cars=slots.map(slot=>({col:Math.floor(slot/4),lane:slot%4,bias:draw(rng,-.045,.045),a:draw(rng,.11,random?.36:.28),w:draw(rng,.65,2.3)*tau,phi:draw(rng,0,tau)}));
 const waves=Array.from({length:3},(_,j)=>[draw(rng,.06,.16),draw(rng,.55+j,1.25+j)*tau,draw(rng,0,tau)]);
 const distance=u=>waves.reduce((sum,[a,w,p])=>sum+a*(Math.cos(p)-Math.cos(w*u+p))/w,u);
 const start=draw(rng,.15,.85),end=model.L-draw(rng,6.55,6.95),norm=distance(1);
 const wallSlope=maxSlope(model.mu)+maxSlope(model.d[1]),axisSlope=(rough+.15)/spacing+macroSlope,step=model.L/200;
 let gap=Infinity;for(let j=0;j<=200;j++){const x=j*step;gap=Math.min(gap,evaluateWall(model,x,1).value-axis(x));}
 // The derivative bound controls the length between adjacent grid samples.
 const shift=gap-.5*step*(wallSlope+axisSlope)-4.05-.41-draw(rng,1.1,random?4.2:2);
 return {axis,byLane,cars,colStep,distance,norm,start,end,shift};
}
function independentUpperPose(model,t,car,random){
 const cache=independentPlans[Number(random)];let p=cache.get(model);if(!p){p=independentUpperPlan(model,random);cache.set(model,p);}
 const tail=Math.max(0,t-100),u=(Math.min(t,100)-1+tail/Math.hypot(1,4*tail))/horizon,mid=Math.sin(Math.PI*u)**2;
 const a=p.cars[car],lane=p.byLane[a.lane];
 let x=p.start+(p.end-p.start)*p.distance(u)/p.norm+mid*(lane.bias+lane.swing*Math.sin(lane.freq*u+lane.phase));
 for(let j=0;j<a.col;j++){
  const [v,w,ph]=lane.gaps[j];x+=p.colStep[j]+mid*v*(1+Math.sin(w*u+ph))/2;
 }
 // Cars on the same lane keep ordered column gaps. Different lanes leave a
 // safety margin for the bounded lateral motion and the maximum curve slope.
 const y=p.shift+p.axis(x)+(a.lane-1.5)*2.7+a.bias+a.a*Math.sin(a.w*u+a.phi);
 return [x,y];
}

// Split the 5 x 4 entrance slots like a checkerboard. Each ten-car subset
// skips adjacent slots in every row and column. Choose the subset with the
// largest measured minimum start distance, then spread its smaller prefixes.
function spreadStartOrder(cars,starts){
 const distance=starts.map(([x,y])=>starts.map(([qx,qy])=>Math.hypot(x-qx,y-qy)));
 const groups=[[],[]];
 cars.forEach(({col,lane},i)=>groups[(col+Math.floor(lane+2))%2].push(i));
 const clearance=group=>Math.min(...group.flatMap((i,k)=>group.slice(k+1).map(j=>distance[i][j])));
 if(clearance(groups[1])>clearance(groups[0]))groups.reverse();
 // Prefer a compact initial triangle once every pair is at least 6 m apart.
 // In a narrow passage choose the largest achievable minimum instead.
 const first=groups[0];
 let order=[],bestGap=-1,bestSpan=Infinity;
 for(const [a,i] of first.entries())for(const j of first.slice(a+1)){
  if(cars[i].lane===cars[j].lane || (cars[i].winding!==undefined && cars[i].winding===cars[j].winding))continue;
  for(const k of first){
   if(cars[k].lane===cars[i].lane || cars[k].lane===cars[j].lane)continue;
   const edges=[distance[i][j],distance[j][k],distance[k][i]];
   const gap=Math.min(6,...edges),span=Math.max(...edges);
   if(gap>bestGap || (gap===bestGap && span<bestSpan)){
    order=[i,j,k];bestGap=gap;bestSpan=span;
   }
  }
 }
 for(const group of groups){
  const remaining=group.filter(i=>!order.includes(i));
  while(remaining.length){
   let best=0,bestDistance=-1;
   for(const [k,i] of remaining.entries()){
    const gap=Math.min(...order.map(j=>distance[i][j]));
    if(gap>bestDistance){bestDistance=gap;best=k;}
   }
   order.push(remaining.splice(best,1)[0]);
  }
 }
 return order;
}

// The entire path RNG is addressed independently of the spline, wall draws and
// estimator. Each lane draws a separate positive speed law and entrance/exit.
// Cars sharing a lane retain longitudinal order through independent gap waves.
const surveyPlans=new WeakMap();
function surveyPlan(model,route){
 const rng=createRng(model.seed,'independent upper survey v3',route),cars=[];
 const mildOrWinding=new Set();
 for(const parity of [0,1]){
  const slots=Array.from({length:20},(_,i)=>i).filter(i=>(Math.floor(i/4)+i%4)%2===parity);
  for(let i=slots.length-1;i>0;i--){const j=Math.floor(rng.uniform()*(i+1));[slots[i],slots[j]]=[slots[j],slots[i]];}
  for(const i of slots.slice(0,3+Math.floor(5*rng.uniform())))mildOrWinding.add(i);
 }
 const lanes=Array.from({length:4},(_,lane)=>{
  const r=createRng(model.seed,'independent upper pace v3',route,lane);
  const start=draw(r,.15,.85),end=model.L-draw(r,7,10);
  // Integrate the linear velocity interpolant exactly. Its minimum is positive,
  // including between snapshots. Each lane has a separately drawn travel distance.
  const strong=model.speedProfile==='variable',knots=Array.from({length:6},()=>{
   const u=r.uniform();return strong?.12+2.8*u**2:.45+1.35*u;
  });
  const integral=[0];
  for(let j=1;j<knots.length;j++)integral.push(integral[j-1]+(knots[j-1]+knots[j])/10);
  const travel=u=>{
   if(u>=1)return 1+(u-1)*knots[5]/integral[5];
   const j=Math.floor(5*u),v=5*u-j;
   return (integral[j]+v*(knots[j]+.5*v*(knots[j+1]-knots[j]))/5)/integral[5];
  };
  const gaps=Array.from({length:4},()=>({start:draw(r,1.30,1.46),end:draw(r,1.32,1.51),
   swing:draw(r,1.4,3.4),phase:draw(r,0,tau),cycles:draw(r,.55,1.15)}));
  return {start,end,travel,gaps,margin:draw(r,1.95,2.55)};
 });
 for(let slot=0;slot<20;slot++){
  const r=createRng(model.seed,'independent upper bends v3',route,slot);
  const winding=route==='random' && mildOrWinding.has(slot);
  const bends=route==='straight'?[]:[
   {amplitude:winding?draw(r,3.55,4):draw(r,.85,1.45),frequency:tau*draw(r,.8,1.55),phase:draw(r,0,tau)},
   {amplitude:winding?draw(r,.55,.85):draw(r,.25,.6),frequency:tau*draw(r,1.8,2.6),phase:draw(r,0,tau)}
  ];
  cars.push({col:Math.floor(slot/4),lane:slot%4,winding:route==='random'?winding:undefined,bends});
 }
 // Disjoint lateral bands allow independently paced lanes to pass. The extra
 // space covers the causal guide's maximum slope for cars less than 1.2 m apart.
 let top=draw(rng,-4,2.5);
 for(const [i,lane] of lanes.entries()){
  const radius=Math.max(...cars.filter(car=>car.lane===i).map(car=>car.bends.reduce((s,b)=>s+b.amplitude,0)));
  lane.y=top-radius;top=lane.y-radius-lane.margin;
 }
 const guideValues=[0,0,0,0],observed=[];
 function guide(x){
  if(route!=='corridor')return 0;
  // A trailing 7-sample spatial average. Both interpolation endpoints only
  // depend on wall samples behind this vehicle's x. Its first 12 m are neutral.
  const j=Math.floor(x/3),v=x/3-j;
  for(let k=guideValues.length;k<=j+1;k++){
   const q=(k-4)*3;
   const value=q===0?0:3*Math.tanh((evaluateWall(model,q,1).value-21)/9);
   observed.push(value);
   const previous=guideValues[k-1];
   guideValues.push(previous+(value-(observed.at(-8)??0))/7);
  }
  return guideValues[j]+(guideValues[j+1]-guideValues[j])*v*v*(3-2*v);
 }
 function pose(t,car){
  const lane=lanes[car.lane],tail=Math.max(0,t-100);
  const u=(Math.min(t,100)-1+tail/(1+10*tail))/horizon,q=lane.travel(u);
  const start=model.drivePastEnds?lane.start-13.25:lane.start;
  const end=model.drivePastEnds?lane.end+15.6:lane.end;
  let x=start+(end-start)*q;
  for(let col=0;col<car.col;col++){
   const gap=lane.gaps[col];
   const blend=Math.sin(Math.PI*q)**2*(.65+.35*Math.sin(tau*gap.cycles*q+gap.phase));
   x+=gap.start+(gap.end-gap.start)*q+gap.swing*blend;
  }
  return [x,lane.y+waveSum(car.bends,x/model.L)+guide(Math.max(0,Math.min(model.L,x)))];
 }
 // Position-independent survey order. Early starts use the neutral guide.
 const order=spreadStartOrder(cars,cars.map(car=>pose(1,car)));
 return (t,id)=>pose(t,cars[order[id]]);
}
function surveyPose(model,t,car,straight){
 const route=straight==='random'?'random':straight?'straight':'corridor';
 let plans=surveyPlans.get(model);
 if(!plans){plans=new Map();surveyPlans.set(model,plans);}
 if(!plans.has(route))plans.set(route,surveyPlan(model,route));
 return plans.get(route)(t,car);
}

const startOrders=[new WeakMap(),new WeakMap(),new WeakMap()];

/** Ground-truth only. t is a one-based (possibly fractional) frame; car is
 * zero-based, independent of requested fleet size. Returns world [x,y] in m.
 * Time/space after the one-time seed draw are O(1) for each pose. */
export function layeredForwardPose(model,t,car,straight=false){
 if(!Number.isFinite(t)||t<1||!Number.isInteger(car)||car<0||car>=20)throw new RangeError('Invalid layered route time or vehicle');
 if(model.fleetMotionRevision===closeFleetMotionRevision && model.wallSide==='upper')return surveyPose(model,t,car,straight);
 const upperCurves=(model.routeRevision===upperRouteRevision || model.routeRevision==='vehicle-paths-v2') && model.wallSide==='upper' && straight!==true;
 if(usesSpacedFleet(model.fleetMotionRevision)){
  const random=straight==='random',cache=startOrders[random?2:Number(straight)];
  if(!cache.has(model)){
   const starts=Array.from({length:20},(_,i)=>upperCurves?vehicleUpperPose(model,1,i,random):entrancePose(model,1,i,straight));
   const plan=(upperCurves?vehiclePlans[Number(random)]:entrancePlans).get(model);
   cache.set(model,spreadStartOrder(plan.cars,starts));
  }
  car=cache.get(model)[car];
 }
 if(upperCurves)
  return vehicleUpperPose(model,t,car,straight==='random');
 if(straight==='random'){
  if(model.wallSide!=='upper')throw new RangeError('Random travel requires a single upper wall.');
  return independentUpperPose(model,t,car,true);
 }
 if(!straight&&model.wallSide==='upper'&&model.routeRevision==='independent-paths-v1')return independentUpperPose(model,t,car,false);
 if(model.driveFromEntrance===true)return entrancePose(model,t,car,straight);
 let p=plans.get(model);if(!p){p=makePlan(model);plans.set(model,p);}
 const u=(t-1)/horizon,a=p.cars[car];
 let x=p.entrance+(p.exit-p.entrance)*p.integral(u)/p.norm;
 for(let k=0;k<a.col;k++){const [base,amp,w,phase]=p.gaps[k];x+=base+amp*(1+Math.sin(w*u+phase));}
 x+=a.ax*Math.sin(a.wx*u+a.px);
 const lateral=1.55*a.lane+a.bias;
 if(straight){
  if(model.wallSide!=='upper')throw new RangeError('The straight layered route requires an upper wall.');
  p.straightTop??=twoLayerWallBounds(model).wallRanges[1][0];
  return [x,p.straightTop-2.75+lateral];
 }
 const bounded=Math.min(model.L,Math.max(0,x)),dist=x-bounded,c=evaluateCentre(model,bounded);
 // A bounded smooth tangent extension avoids an abrupt heading change just
 // beyond the last physical wall sample. Within the wall interval |offset|<2.
 const centre=c.value+c.first*dist/(1+Math.abs(dist)/6);
 const [amp,w,phi]=p.bends[a.col];
 const y=centre+(model.routeOffset??0)+lateral+.07*Math.sin(p.cycles*u+p.phase)+amp*Math.sin(w*u+phi)+a.ay*Math.sin(a.wy*u+a.py);
 return [x,y];
}
