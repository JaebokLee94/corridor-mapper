import assert from 'node:assert/strict';
import test from 'node:test';
import {layeredForwardPose} from '../../drf/layered-forward-route.mjs';
import {createTwoLayerWallModel,evaluateCentre,evaluateWall} from '../../drf/wall.mjs';
import {createSceneGeometry,normalizeInput,truePoses} from '../../drf/scenario.mjs';
import {simulatorSettings} from '../../drf/experiment-settings.mjs';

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
     if(x<=wallModel.L){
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

test('entrance option keeps every individual in entrance and exit bands with safe nested formation',()=>{
 for(const kind of ['upper','lower','both','straight']){
  const straight=kind==='straight';
  for(const seed of [47,9281,728834]){
   const input=normalizeInput(simulatorSettings({scene:'layered',wallSide:straight?'upper':kind,...(straight?{route:'straight'}:{}),
    seed,vehicles:20,snapshots:120,rightMethod:'spline-slam'}));
   const {wallModel:m}=createSceneGeometry(input),model={...m,driveFromEntrance:true};
   const fleet=t=>Array.from({length:20},(_,i)=>layeredForwardPose(model,t,i,straight));
   const first=fleet(1),last=fleet(100);let old=first;
   for(const p of first)assert.ok(p[0]>=0&&p[0]<=7);
   for(const p of last)assert.ok(p[0]>=93&&p[0]<=100);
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

test('upper corridor tracks only the three centre samples and the random course keeps its shape across walls',()=>{
 const makeWall=wallSeed=>({...createTwoLayerWallModel({seed:wallSeed,L:100,wallSide:'upper',sigmaM:7,deltaM:16}),
  driveFromEntrance:true,routeRevision:'independent-paths-v1',seed:121});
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
