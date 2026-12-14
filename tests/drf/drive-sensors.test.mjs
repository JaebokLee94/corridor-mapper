import test from 'node:test';
import assert from 'node:assert/strict';
import {gzipSync} from 'node:zlib';
import {serialize} from 'node:v8';
import {driveNoise,measureDrive} from '../../drf/drive-sensors.mjs';
import {receiverWire} from '../../drf/slam-measurements.mjs';
import {comparisonLane,simulatorPageSettings} from '../../drf/experiment-settings.mjs';
import {createSceneGeometry,generateScenario,generateSnapshot,generateTruthSnapshot,normalizeInput} from '../../drf/scenario.mjs';
import {createScenarioPreparer} from '../../drf/prepare-scenario.mjs';
import {fetchPublicScene} from '../../drf/public-measure.mjs';
import {remoteScenario} from '../../tools/dgx/client.mjs';

const direct='spline-slam-range',driveId='drive-slam',survey='drive-slam-survey';
const base={scene:'reference',vehicles:3,snapshots:13,seed:4,roughness:0,lambda0:0};

test('paired noise cancels for known signed speeds, hold, reversal and a 45° turn',()=>{
  assert.deepEqual(driveNoise,{dt:.5,speed:.06,yawRate:.002,heading:Math.PI/600,start:.3});
  const run=track=>{
    const bearings=[];
    return track.slice(1).map((p,k)=>measureDrive([p],[track[k]],bearings,37,k+2)[0]);
  };
  const drive=run([[0,0],[0,0],[0,2],[0,2],[0,1],[1,2]]);
  const ref=run([[0,0],[0,0],[1,0],[2,0],[3,0],[4,0]]);
  // Float64 roundoff after subtracting independent analytic expectations.
  const close=(a,b)=>assert.ok(Math.abs(a-b)<1e-12,a+' vs '+b);
  assert.equal(drive[0].speed,0);
  assert.deepEqual(drive.map(r=>'headingRad' in r),[false,true,false,false,false]);
  close(drive[1].headingRad-ref[1].headingRad,Math.PI/2);
  for(const [k,speed] of [0,4,0,-2,2*Math.SQRT2].entries()){
    close(drive[k].speed-ref[k].speed,k?speed-2:0);
    close(drive[k].yawRate-ref[k].yawRate,k===4?-Math.PI/2:0);
  }
  assert.throws(()=>measureDrive([[0,0]],[[0,1]],[],1,8),/history/);
});

test('survey and drive lanes isolate their observations even with APs and exact pHat on the other lane',()=>{
  const mixed={...base,scene:'layered',wallSide:'upper',route:'straight',snapshots:100,
    leftMethod:direct,apMode:'single',sigmaP:0};
  const geometry=createSceneGeometry(simulatorPageSettings({...mixed,rightMethod:driveId}));
  for(const rightMethod of [driveId,survey])for(const t of [1,2,9]){
    const cfg=simulatorPageSettings({...mixed,rightMethod});
    const {wire,truth}=generateSnapshot(cfg,geometry.spans,t,geometry.wallModel);
    const ap=receiverWire(wire,direct,comparisonLane(cfg,'echoSpline').input);
    assert.ok(ap.slamAP && !('slamDrive' in ap) && !('slamDriveStarts' in ap));
    const forbidden=()=>assert.fail('read an undeclared measurement');
    Object.defineProperty(wire,'slamAP',{get:forbidden});
    Object.defineProperty(wire.configs[0],'pHat_i',{get:forbidden});
    if(t>1)Object.defineProperty(wire.slamDrive[0],'p',{get:forbidden});
    const drive=receiverWire(wire,rightMethod,cfg);
    assert.deepEqual(drive,receiverWire(drive,rightMethod,cfg));
    assert.ok(!('slamAP' in drive) && !('pHat_i' in drive.configs[0]));
    assert.equal('slamDrive' in drive,t>1);
    assert.equal('slamDriveStarts' in drive,t===1 && rightMethod===survey);
    if(drive.slamDriveStarts){
      assert.deepEqual(drive.slamDriveStarts[0],truth.p[0]);
      assert.notDeepEqual(drive.slamDriveStarts[1],truth.p[1]);
    }
    if(t>1){
      assert.ok(!('p' in drive.slamDrive[0]));
      assert.throws(()=>receiverWire({...drive,slamDrive:[]},rightMethod,cfg),/drive/);
    }
  }
});

test('drive readings are causal, identical across lanes, cache, random access and mocked DGX blocks',async t=>{
  const raw=simulatorPageSettings({...base,rightMethod:driveId,leftMethod:survey});
  const input=normalizeInput(raw),geometry=createSceneGeometry(input);
  const truth=Array.from({length:13},(_,i)=>generateTruthSnapshot(input,geometry.spans,i+1,geometry.wallModel));
  const prepare=createScenarioPreparer({cache:{getTruthBundle:async()=>({bundle:{geometry,truth},source:'memory'})}});
  const expected=await generateScenario(raw);
  const baseline=await generateScenario({...input,rightMethod:direct});
  assert.deepEqual(expected.truth,baseline.truth);
  assert.deepEqual(expected.wire.slice(0,5),(await generateScenario({...raw,snapshots:5})).wire);
  for(const [i,w] of expected.wire.entries()){
    const d=receiverWire(w,driveId,raw),s=receiverWire(w,survey,comparisonLane(raw,'echoSpline').input);
    assert.deepEqual(d.slamDirectRanges,baseline.wire[i].slamDirectRanges);
    assert.deepEqual(d.slamDrive,s.slamDrive);
    assert.ok(!('slamDriveStarts' in d));
    if(i===0)assert.ok(s.slamDriveStarts && !('slamDrive' in s));
    else assert.equal(d.slamDrive.every(r=>'headingRad' in r),i===1);
  }
  for(const k of [13,4,1])assert.deepEqual(generateSnapshot(raw,geometry.spans,k,geometry.wallModel).wire,expected.wire[k-1]);
  assert.deepEqual((await prepare(raw)).wire,expected.wire);
  const transport=node=>async(_,req)=>{
    const block=JSON.parse(req.body),{start,end}=block;
    assert.deepEqual(block.input,input);
    const frames=truth.slice(start-1,end).map(frame=>node?
      generateSnapshot(input,geometry.spans,frame.t,geometry.wallModel):frame);
    const reply={start,end,geometry,frames};
    return new Response(gzipSync(node?serialize(reply):JSON.stringify(reply)),{headers:{'x-echomap-protocol':'1'}});
  };
  assert.deepEqual((await fetchPublicScene(raw,()=>{},transport(false))).wire,expected.wire);
  t.mock.method(globalThis,'fetch',transport(true));
  assert.deepEqual((await remoteScenario(raw,'http://127.0.0.1')).wire,expected.wire);
});
