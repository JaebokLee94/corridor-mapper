import test from 'node:test';
import assert from 'node:assert/strict';
import {gzipSync} from 'node:zlib';
import {normalizeInput,createSceneGeometry,generateTruthSnapshot,measureTruthSnapshot,truePoses} from '../../drf/scenario.mjs';
import {receiverWire} from '../../drf/slam-measurements.mjs';
import {fetchPublicScene} from '../../drf/public-measure.mjs';
import relay,{publicBlock} from '../../tools/dgx/public/relay.mjs';
test('public transport preserves seeded noise, pair identity and chronology; wrong endpoint, missing frames and order are rejected',async()=>{
 const input=normalizeInput({scene:'reference',vehicles:3,snapshots:13,seed:21933,roughness:0});
 const geometry=createSceneGeometry(input);
 const truth=Array.from({length:13},(_,k)=>generateTruthSnapshot(input,geometry.spans,k+1,geometry.wallModel));let corrupt=false;
 const fromGPU=async(_,req)=>{const {start,end}=publicBlock(JSON.parse(req.body));
 const frames=truth.slice(start-1,end);if(corrupt)frames.reverse();
 return new Response(gzipSync(JSON.stringify({start,end,geometry,frames})));};
 const trace=[],r=await fetchPublicScene(input,n=>trace.push(n),fromGPU);
 assert.deepEqual(trace,[12,13]);assert.deepEqual(r.wire,truth.map(s=>measureTruthSnapshot(input,s).wire));
 corrupt=true;await assert.rejects(fetchPublicScene(input,()=>{},fromGPU),/out of order/);
 assert.throws(()=>publicBlock({input:{vehicles:20},start:1,end:12}));
 const forbidden=await relay.fetch(new Request('https://example.org/v1/physical',{method:'POST'}),{});assert.equal(forbidden.status,403);
 assert.equal((await relay.fetch(new Request('https://example.org/agent'),{})).status,403);
});

test('a physical service that ignores the straight route cannot supply its measurements',async()=>{
 const input=normalizeInput({scene:'layered',wallSide:'upper',route:'straight',vehicles:3,snapshots:1,seed:8128});
 const geometry=createSceneGeometry({...input,route:undefined});
 const frame=generateTruthSnapshot(input,geometry.spans,1,geometry.wallModel);
 const oldService=async()=>new Response(gzipSync(JSON.stringify({start:1,end:1,geometry,frames:[frame]})));
 await assert.rejects(fetchPublicScene(input,()=>{},oldService),/does not support the requested trajectory/);
});

test('public physical block replay releases only the requested surveys before estimator dispatch',async()=>{
 const raw={scene:'reference',vehicles:3,snapshots:2,seed:265,sigmaP:.5,sigmaD:.4,roughness:0};
 const input=normalizeInput({...raw,rightMethod:'spline-slam'}),geometry=createSceneGeometry(input);
 const frames=[1,2].map(t=>generateTruthSnapshot(input,geometry.spans,t,geometry.wallModel));
 const fetchBlock=async()=>new Response(gzipSync(JSON.stringify({start:1,end:2,geometry,frames})));
 const noRange=await fetchPublicScene({...raw,rightMethod:'spline-slam'},()=>{},fetchBlock);
 const ranged=await fetchPublicScene({...raw,rightMethod:'spline-slam-range'},()=>{},fetchBlock);
 assert.deepEqual(noRange.wire[0].slamKnownStarts,frames[0].p);
 assert.deepEqual(Object.keys(noRange.wire[1]).sort(),['configs','t']);
 assert.ok(noRange.wire.every(w=>!('slamDirectRanges' in w)));
 assert.ok(ranged.wire.every(w=>!('slamKnownStarts' in w)));
 assert.deepEqual(ranged.wire[0].slamAnchorStart,frames[0].p[0]);
 assert.deepEqual(noRange.wire.map(w=>w.configs),ranged.wire.map(w=>w.configs));
});

test('live legacy DGX heading requires matching native start; recorded packets retain missing heading',async()=>{
 const raw={scene:'layered',vehicles:3,snapshots:2,seed:265,rightMethod:'spline-slam-range',slamInitialHeading:true};
 const input=normalizeInput(raw),geometry=createSceneGeometry(input);
 const frames=[1,2].map(t=>generateTruthSnapshot(input,geometry.spans,t,geometry.wallModel));
 assert.ok(!Object.hasOwn(frames[0],'v1InitialHeadingRad'));
 const fetchBlock=async(_,request)=>{
   const packet=JSON.parse(request.body);
   assert.ok(!Object.hasOwn(packet.input,'requireInitialV1Heading'));
   const {start,end}=publicBlock(packet);
   return new Response(gzipSync(JSON.stringify({start,end,geometry,frames})));
 };
 const result=await fetchPublicScene(raw,()=>{},fetchBlock);
 const h=1e-5,position=t=>truePoses(t,1,geometry.wallModel,input.trajectory)[0];
 const lo=position(1-h),hi=position(1+h),expected=Math.atan2(hi[1]-lo[1],hi[0]-lo[0]);
 assert.equal(result.measurementBackend,'public-dgx-cuda');
 assert.ok(Math.abs(result.wire[0].slamAnchorHeadingRad-expected)<1e-7);
 assert.ok(!Object.hasOwn(result.wire[1],'slamAnchorHeadingRad'));
 const old=measureTruthSnapshot({...raw,slamInitialHeading:false},frames[0]).wire;
 assert.ok(!Object.hasOwn(receiverWire(old,raw.rightMethod,raw),'slamAnchorHeadingRad'));
 frames[0].p[0][1]+=.005;
 await assert.rejects(fetchPublicScene(raw,()=>{},fetchBlock),/V1 initial position disagrees/);
});

test('an 80 m response cannot supply measurements for a 100 m layered scene',async()=>{
 const raw={scene:'layered',wallSide:'upper',vehicles:3,snapshots:1,seed:17};
 const old=normalizeInput(raw),geometry=createSceneGeometry(old);
 const frame=generateTruthSnapshot(old,geometry.spans,1,geometry.wallModel);
 const legacyService=async()=>new Response(gzipSync(JSON.stringify({start:1,end:1,geometry,frames:[frame]})));
 await assert.rejects(fetchPublicScene({...raw,wallLengthM:100},()=>{},legacyService),/different wall length/);
});

test('a 100 m physical service using the previous vehicle speed is rejected',async()=>{
 const old=normalizeInput({scene:'layered',wallSide:'upper',wallLengthM:100,vehicles:3,snapshots:1,seed:17});
 const geometry=createSceneGeometry(old),frame=generateTruthSnapshot(old,geometry.spans,1,geometry.wallModel);
 const stale=async()=>new Response(gzipSync(JSON.stringify({start:1,end:1,geometry,frames:[frame]})));
 await assert.rejects(fetchPublicScene({...old,driveToWallEnd:true},()=>{},stale),/different wall length or drive speed/);
 await assert.rejects(fetchPublicScene({...old,drivePastEnds:true},()=>{},stale),/different wall length or drive speed/);
});
