import assert from 'node:assert/strict';
import test from 'node:test';
import {layeredForwardPose} from '../../drf/layered-forward-route.mjs';
import {createTwoLayerWallModel,evaluateCentre,evaluateWall} from '../../drf/wall.mjs';
import {createSceneGeometry,normalizeInput,truePoses} from '../../drf/scenario.mjs';
import {simulatorSettings,experimentSettings} from '../../drf/experiment-settings.mjs';
import {closeFleetMotionRevision,previousCloseFleetRevision,fleetMotionRevision,matchesPhysicalSettings} from '../../drf/paper-preset.mjs';
import {truthCacheKey} from '../../drf/truth-cache.mjs';

test('layered SLAM routes vary per seed, preserve fleet prefixes and clear both walls over 120 frames',()=>{
 for(const kind of ['upper','lower','both','straight']){
  const speeds=new Set(),starts=new Set(),ends=new Set();
  for(const seed of [341,9351,170539]){
   const input=normalizeInput(simulatorSettings({scene:'layered',wallSide:kind==='straight'?'upper':kind,
    ...(kind==='straight'?{route:'straight'}:{}),seed,vehicles:20,snapshots:120,rightMethod:'spline-slam'}));
   const {wallModel}=createSceneGeometry(input),at=t=>truePoses(t,20,wallModel,input.trajectory),first=at(1);
   starts.add(first.map(([x])=>x.toFixed(3)).join());ends.add(at(100).map(([x])=>x.toFixed(3)).join());
   const pace=[];let prior=first;
   for(let t=1.5;t<=120;t+=.5){
    const q=at(t);
    assert.deepEqual(q.slice(0,3),truePoses(t,3,wallModel,input.trajectory));
    assert.deepEqual(q.slice(0,10),truePoses(t,10,wallModel,input.trajectory));
    for(const [i,[x,y]] of q.entries()){
     assert.ok(x>prior[i][0]);if(kind==='straight')assert.equal(y,first[i][1]);
     if(x>=0 && x<=wallModel.L){
      if(kind==='both')assert.ok(Math.abs(y-evaluateCentre(wallModel,x).value)<2);
      if(kind==='both'||kind==='lower')assert.ok(y-evaluateWall(wallModel,x,0).value>=1-1e-8);
      if(kind!=='lower')assert.ok(evaluateWall(wallModel,x,1).value-y>=1-1e-8);
     }
     for(let j=0;j<i;j++)assert.ok(Math.hypot(x-q[j][0],y-q[j][1])>=1.2);
    }
    pace.push((q[0][0]-prior[0][0]).toFixed(4));prior=q;
   }
   speeds.add(pace.join());
   assert.throws(()=>layeredForwardPose(wallModel,1,20));
  }
  assert.deepEqual([starts.size,ends.size,speeds.size],[3,3,3]);
 }
});

test('archived entrance runs keep every individual in the original bands with safe nested formation',()=>{
 for(const kind of ['upper','lower','both','straight']){
  const straight=kind==='straight';
  for(const seed of [47,9281,728834]){
   const settings=simulatorSettings({scene:'layered',wallSide:straight?'upper':kind,...(straight?{route:'straight'}:{}),
    seed,vehicles:20,snapshots:120,rightMethod:'spline-slam'});
   const input=experimentSettings({...settings,drivePastEnds:undefined});
   const {wallModel:m}=createSceneGeometry(input),model={...m,driveFromEntrance:true};
   const fleet=t=>Array.from({length:20},(_,i)=>layeredForwardPose(model,t,i,straight));
   const first=fleet(1),last=fleet(100);let old=first;
   for(const p of first)assert.ok(p[0]>=0&&p[0]<=(kind==='both'?10:7));
   for(const p of last)assert.ok(p[0]>=(kind==='upper'||straight?90:93)&&p[0]<=100);
   for(let t=1.5;t<=120;t+=.5){
    const now=fleet(t);
    for(const [i,[x,y]] of now.entries()){
     assert.ok(x>old[i][0]&&x<=100);
     if(straight)assert.equal(y,first[i][1]);else if(kind==='both')assert.ok(Math.abs(y-evaluateCentre(model,x).value)<2);
     if(kind!=='lower')assert.ok(evaluateWall(model,x,1).value-y>=1);
     if(kind==='both'||kind==='lower')assert.ok(y-evaluateWall(model,x,0).value>=1);
     for(let j=0;j<i;j++)assert.ok(Math.hypot(x-now[j][0],y-now[j][1])>=1.2);
    }
    old=now;
   }
  }
 }
});

for(const routeRevision of ['independent-paths-v1','vehicle-paths-v2'])test(`upper corridor uses broad centre bends and random shapes survive wall changes (${routeRevision})`,()=>{
 const makeWall=wallSeed=>({...createTwoLayerWallModel({seed:wallSeed,L:100,wallSide:'upper',sigmaM:7,deltaM:16}),
  driveFromEntrance:true,routeRevision,seed:121});
 const reference=makeWall(121),changed=makeWall(190434);
 const sameCentre={...reference,d:changed.d};
 function relativeShapeError(route,wall){
  const shift=layeredForwardPose(wall,1,0,route)[1]-layeredForwardPose(reference,1,0,route)[1];
  let maxError=0;
  for(const t of [1,23,51,78,100]){
   for(const car of [0,2,9,19]){
    const [ax,ay]=layeredForwardPose(reference,t,car,route),[bx,by]=layeredForwardPose(wall,t,car,route);
    assert.equal(ax,bx);
    maxError=Math.max(maxError,Math.abs(by-ay-shift));
   }
  }
  return maxError;
 }
 assert.ok(relativeShapeError(false,sameCentre)<1e-10);
 assert.ok(relativeShapeError(false,changed)>.1);
 assert.ok(relativeShapeError('random',changed)<1e-10);
});

test('upper menu gives each car its own spatial bends and speed history, or a distinct straight start',()=>{
 for(const route of [undefined,'random','straight']){
  const priorSeeds=[];
  for(const seed of [11,203]){
   const settings={scene:'layered',wallSide:'upper',route,vehicles:10,snapshots:100,seed};
   const input=simulatorSettings(settings),m=createSceneGeometry(input).wallModel;
   const slam=simulatorSettings({...settings,rightMethod:'spline-slam'}),other=createSceneGeometry(slam).wallModel;
   const first=truePoses(1,10,m),last=truePoses(100,10,m);
   priorSeeds.push(first);
   for(const t of [1,25,63,100])assert.deepEqual(truePoses(t,10,m),truePoses(t,10,other,slam.trajectory));
   for(const [i,p] of first.entries()){
    assert.ok(Math.abs(p[0]+10)<=5+1e-10 && Math.abs(last[i][0]-110)<=5+1e-10);
    for(const q of first.slice(0,i))assert.ok(Math.hypot(p[0]-q[0],p[1]-q[1])>=1.2);
   }
   const frames=Array.from({length:100},(_,t)=>truePoses(t+1,10,m));
   for(const [t,poses] of frames.entries())for(const [i,[x,y]] of poses.entries()){
    if(t)assert.ok(x>frames[t-1][i][0]);
    if(x>=0 && x<=m.L)assert.ok(evaluateWall(m,x,1).value-y>=1);
    for(const [qx,qy] of poses.slice(0,i))assert.ok(Math.hypot(x-qx,y-qy)>=1.2);
    if(route==='straight')assert.equal(y,first[i][1]);
   }
   if(route==='straight')continue;
   assert.notEqual(truthCacheKey(input),truthCacheKey({...input,routeRevision:'independent-paths-v1'}));
   // Compare heights at the same world x, removing constant offsets so that
   // displaced copies of one curve cannot pass just by traveling at different speeds.
   const shapes=first.map((_,i)=>Array.from({length:17},(_,k)=>{
    const x=10+5*k,j=frames.findIndex(f=>f[i][0]>=x);
    const [a,b]=frames[j-1][i],[c,d]=frames[j][i];
    return b+(d-b)*(x-a)/(c-a);
   }));
   for(const [i,shape] of shapes.entries())for(let j=0;j<i;j++){
    const differences=shape.map((y,k)=>y-shapes[j][k]);
    assert.ok(Math.max(...differences)-Math.min(...differences)>.5);
    // A constant speed offset also fails. Resolve speed histories to 1 cm/frame.
    const speedDifferences=frames.slice(1).map((f,t)=>(f[i][0]-frames[t][i][0])-(f[j][0]-frames[t][j][0]));
    assert.ok(Math.max(...speedDifferences)-Math.min(...speedDifferences)>.01);
   }
  }
  assert.notDeepEqual(priorSeeds[0],priorSeeds[1]);
 }
});

test('corridor follows part of a broad upper-wall rise and smooths metre-scale ripples',()=>{
 const input=simulatorSettings({scene:'layered',wallSide:'upper',seed:11});
 const flat={...createTwoLayerWallModel({L:100,wallSide:'upper',seed:11,sigmaM:0,sigmaDGeometry:0,deltaD:1}),
  driveFromEntrance:true,routeRevision:input.routeRevision};
 const changeUpper=offset=>{
  const d=flat.d[1],coefficients=d.coefficients.map((_,i)=>offset(d.origin+(d.start+i)*d.spacing,i));
  return {...flat,d:[null,{...d,coefficients}]};
 };
 // Uniform cubic splines reproduce a linear wall exactly away from the
 // clamped guide ends. Subtraction cancels the identical vehicle-specific bends.
 const ramp=changeUpper(x=>.2*x),ripple=changeUpper((_,i)=>i%2?2:-2);
 for(const car of [0,2,9]){
  const at=(wall,t,route)=>layeredForwardPose(wall,t,car,route);
  for(const route of [false,'random']){
   const a=at(flat,32,route),b=at(flat,70,route);
   const change=(wall,t)=>at(wall,t,route)[1]-at(flat,t,route)[1];
   const gain=(change(ramp,70)-change(ramp,32))/(.2*(b[0]-a[0]));
   assert.ok(Math.abs(gain-(route==='random'?0:.6))<1e-9);
   const rippleChanges=Array.from({length:40},(_,i)=>change(ripple,31+i));
   assert.ok(Math.max(...rippleChanges)-Math.min(...rippleChanges)<.08);
  }
 }
});

test('menu fleets spread their starts and mix mild and winding random tracks across seeds',()=>{
 const firstCarKinds=new Set();
 for(const seed of [2053990066,1,11,33,81,203])for(const config of ['upper','random','straight','lower','both']){
  const route=['random','straight'].includes(config)?config:undefined;
  const wallSide=route?'upper':config;
  const input=simulatorSettings({scene:'layered',wallSide,route,seed,vehicles:10,snapshots:100,rightMethod:'spline-slam-range',
   sigmaM:5.7,deltaM:16,sigmaDGeometry:1.95,deltaD:15});
  const geometry=createSceneGeometry(input),m=geometry.wallModel;
  const frames=Array.from({length:100},(_,t)=>truePoses(t+1,10,m,input.trajectory));
  const first=frames[0];
  for(const [i,[x,y]] of first.entries())for(const [qx,qy] of first.slice(0,i))
   assert.ok(Math.hypot(x-qx,y-qy)>=(i<3?3:2),config+' start spacing for seed '+seed);
  const old={...input};delete old.fleetMotionRevision;
  assert.notEqual(truthCacheKey(input),truthCacheKey(old));
  assert.ok(matchesPhysicalSettings(input,geometry));
  assert.equal(matchesPhysicalSettings(input,{...geometry,wallModel:{...m,fleetMotionRevision:undefined}}),false);
  if(route!=='random')continue;
  for(const [t,frame] of frames.entries()){
   assert.deepEqual(frame,truePoses(t+1,10,m));
   for(const [i,[x,y]] of frame.entries()){
    assert.ok(!t||x>frames[t-1][i][0]);
    if(x>=0 && x<=m.L)assert.ok(evaluateWall(m,x,1).value-y>=1);
   }
  }
  // Use the physical peak-to-peak y excursion, independent of any class label.
  const swings=first.map((_,i)=>{
   const ys=frames.map(frame=>frame[i][1]);return Math.max(...ys)-Math.min(...ys);
  });
  assert.ok(Math.min(...swings.slice(0,2))<5 && Math.max(...swings.slice(0,2))>5);
  firstCarKinds.add(swings[0]>5);
 }
 assert.equal(firstCarKinds.size,2);
});

test('archived near-wall random fleets translate with the wall without changing its bends or formation',()=>{
 const make=(wallSeed,revision)=>({...createTwoLayerWallModel({seed:wallSeed,L:100,wallSide:'upper',sigmaM:8,deltaM:12}),
  seed:203,driveFromEntrance:true,routeRevision:'vehicle-paths-v3',fleetMotionRevision:revision});
 const old=make(71,fleetMotionRevision),near=make(71,previousCloseFleetRevision),changed=make(654,previousCloseFleetRevision);
 const pose=(m,t,i)=>layeredForwardPose(m,t,i,'random');
 const shift=pose(changed,1,0)[1]-pose(near,1,0)[1];
 let oldGap=0,newGap=0;
 for(const t of [1,11.5,31,55.5,79,100,105])for(let i=0;i<20;i++){
  const [x,y]=pose(near,t,i),[cx,cy]=pose(changed,t,i),[ox,oy]=pose(old,t,i);
  assert.equal(cx,x);
  assert.ok(Math.abs(cy-y-shift)<1e-10);
  for(let j=0;j<i;j++){
   const [qx,qy]=pose(near,t,j);
   assert.ok(Math.hypot(x-qx,y-qy)>=1.2);
  }
  const gap=evaluateWall(near,x,1).value-y;
  assert.ok(gap>=1.5);
  newGap+=gap;oldGap+=evaluateWall(old,ox,1).value-oy;
 }
 assert.ok((oldGap-newGap)/(7*20)>5,'the mean physical wall distance decreases by more than 5 m on this fixture');
});

test('new straight and random surveys never read wall geometry or the wall acceptance draw',()=>{
 const forbidden=new Set(['mu','m','d','baseline','W','attempt','routeOffset','straightLaneTop']);
 const input={seed:19,L:100,wallSide:'upper',driveFromEntrance:true,fleetMotionRevision:closeFleetMotionRevision};
 const blind=new Proxy(input,{get(target,key){
  assert.ok(!forbidden.has(key),'independent route accessed '+String(key));
  return target[key];
 }});
 for(const route of [true,'random'])for(const t of [1,24.5,53,100])for(const i of [0,2,9,19])
  assert.deepEqual(layeredForwardPose(blind,t,i,route),layeredForwardPose({...input,baseline:200},t,i,route));
});

test('corridor starts and all earlier positions survive a change to the unvisited wall',()=>{
 const model={...createTwoLayerWallModel({L:100,seed:18,wallSide:'upper',sigmaM:0,sigmaDGeometry:0,deltaD:2}),
  driveFromEntrance:true,fleetMotionRevision:closeFleetMotionRevision};
 const d=model.d[1],changed={...model,d:[null,{...d,coefficients:d.coefficients.map((c,i)=>
  d.origin+(d.start+i)*d.spacing >= 54?14:c)}]};
 let lateChange=false;
 for(const t of [1,16,31,45,78,100])for(const i of [0,1,2,9,19]){
  const [x,y]=layeredForwardPose(model,t,i),[qx,qy]=layeredForwardPose(changed,t,i);
  assert.equal(qx,x);
  // Cubic basis support extends two knots left. Before 50 m the walls coincide.
  if(x<=50)assert.equal(qy,y);
  if(x>80 && Math.abs(qy-y)>1)lateChange=true;
 }
 assert.ok(lateChange);
});

test('public and replayed surveys keep each speed profile and use independent lane progress',()=>{
 const raw={scene:'layered',wallSide:'upper',route:'random',vehicles:10,seed:11,rightMethod:'spline-slam'};
 const input=simulatorSettings(raw),stress=simulatorSettings({...raw,speedProfile:'variable'});
 const native=createSceneGeometry(input),variable=createSceneGeometry(stress);
 assert.deepEqual(native.walls,variable.walls);
 const prefix=(geometry,input,t)=>truePoses(t,10,geometry.wallModel,input.trajectory);
 const a=prefix(native,input,1),b=prefix(native,input,100),x=prefix(native,input,46);
 assert.deepEqual(a,prefix(variable,stress,1));
 assert.deepEqual(b,prefix(variable,stress,100));
 assert.notDeepEqual(x,prefix(variable,stress,46));
 const progress=x.map(([v],i)=>(v-a[i][0])/(b[i][0]-a[i][0]));
 assert.ok(Math.max(...progress)-Math.min(...progress)>.12);
 const archived=normalizeInput({...input,fleetMotionRevision:previousCloseFleetRevision});
 assert.equal(archived.fleetMotionRevision,previousCloseFleetRevision);
 assert.notEqual(truthCacheKey(archived),truthCacheKey(input));
 assert.notDeepEqual(truePoses(1,10,createSceneGeometry(archived).wallModel,archived.trajectory),a);
});
