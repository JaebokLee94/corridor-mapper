import test from 'node:test';
import assert from 'node:assert/strict';
import {gzipSync} from 'node:zlib';
import {serialize} from 'node:v8';
import {createSceneGeometry,generateScenario,generateSnapshot,generateTruthSnapshot,normalizeInput} from '../../drf/scenario.mjs';
import {createScenarioPreparer} from '../../drf/prepare-scenario.mjs';
import {createTruthCache} from '../../drf/truth-cache.mjs';
import {receiverWire} from '../../drf/slam-measurements.mjs';
import {comparisonLane,simulatorSettings,simulatorPageSettings} from '../../drf/experiment-settings.mjs';
import {fetchPublicScene} from '../../drf/public-measure.mjs';
import {remoteScenario} from '../../tools/dgx/client.mjs';

const direct='spline-slam-range', echo='spline-slam';
const base={seed:4,scene:'reference',vehicles:3,snapshots:2,sigmaP:.5,sigmaD:.4,roughness:0,lambda0:0};

test('left and right SLAM acquire the same surveys and expose only their own sensors',async()=>{
  const cache=createTruthCache({persistent:null,packaged:null}),prepare=createScenarioPreparer({cache});
  const d=await generateScenario({...base,rightMethod:direct}),e=await generateScenario({...base,rightMethod:echo});
  assert.deepEqual((await prepare({...base,leftMethod:direct,rightMethod:'gat'})).wire,d.wire);
  assert.deepEqual((await prepare({...base,leftMethod:echo})).wire,e.wire);
  for(const [leftMethod,rightMethod] of [[direct,echo],[echo,direct]]){
    const scene=await prepare({...base,leftMethod,rightMethod});
    assert.equal(scene.input.trajectory,'slam-curved');
    for(const [k,wire] of scene.wire.entries()){
      assert.deepEqual(wire,{...d.wire[k],...e.wire[k]});
      assert.deepEqual(receiverWire(wire,echo),receiverWire(e.wire[k],echo));
      assert.deepEqual(receiverWire(wire,direct),receiverWire(d.wire[k],direct));
      assert.deepEqual(receiverWire(wire,'gat'),{t:k+1,configs:d.wire[k].configs});
      assert.equal('pHat_i' in receiverWire(wire,direct).configs[0],false);
      assert.equal('slamKnownStarts' in receiverWire(wire,direct),false);
      assert.equal('slamDirectRanges' in receiverWire(wire,echo),false);
    }
  }
  assert.equal(cache.stats().generated,1);
  const heading={...base,leftMethod:direct,rightMethod:echo,slamInitialHeading:true};
  const survey=await prepare(heading);
  assert.equal(cache.stats().generated,2);
  assert.deepEqual(survey.wire,(await generateScenario(heading)).wire);
  assert(Number.isFinite(survey.wire[0].slamAnchorHeadingRad));
  assert(!('slamAnchorHeadingRad' in receiverWire(survey.wire[0],echo,heading)));
  assert(!('slamAnchorHeadingRad' in survey.wire[1]));
});

test('No Direct AP surveys and Direct ranges coexist on the same free-drive packets',()=>{
  const settings={...base,scene:'layered',wallSide:'upper',route:'free',freeRouteRevision:'wide-bends-v1',
    snapshots:100,apMode:'adaptive12',leftMethod:echo,rightMethod:direct,slamInitialHeading:true};
  const g=createSceneGeometry(settings);
  for(const t of [1,2]){
    const generate=cfg=>generateSnapshot(cfg,g.spans,t,g.wallModel).wire;
    const both=generate(settings);
    assert.deepEqual(both,generate({...settings,leftMethod:direct,rightMethod:echo}));
    assert.equal('slamAnchorHeadingRad' in both,false);
    assert.deepEqual(receiverWire(both,echo,settings),receiverWire(generate({...settings,rightMethod:undefined}),echo,settings));
    assert.deepEqual(receiverWire(both,direct),receiverWire(generate({...settings,leftMethod:undefined,apMode:undefined}),direct));
    assert.equal('slamAP' in receiverWire(both,direct,settings),false);
    assert.equal('slamAP' in receiverWire(both,echo),false);
    assert.equal(both.slamAP.ranges.length,t===1?0:6);
    assert.equal(both.slamDirectRanges.length,3);
  }
});

for(const apMode of ['single','shadow'])test(apMode+' works in either pane without exposing AP ranges to Motion prior',()=>{
  const raw={...base,scene:'layered',wallSide:'upper',route:'free',snapshots:100,apMode};
  const geometry=createSceneGeometry(simulatorPageSettings({...raw,rightMethod:direct}));
  for(const [leftMethod,rightMethod] of [[direct,echo],[echo,direct],[direct,direct]]){
    for(const [leftSlamVariant,slamVariant] of [['geometry','geometry'],['motion','geometry'],['geometry','motion']]){
      const input=simulatorPageSettings({...raw,leftMethod,rightMethod,leftSlamVariant,slamVariant});
      const left=comparisonLane(input,'echoSpline').input,right=comparisonLane(input,'guarded').input;
      const first=leftMethod===direct&&leftSlamVariant==='geometry' || rightMethod===direct&&slamVariant==='geometry';
      for(const t of [1,2]){
        const generate=cfg=>generateSnapshot(cfg,geometry.spans,t,geometry.wallModel).wire;
        const both=generate(input);
        assert.equal(both.slamAP.ranges.length,t===1&&!first?0:6);
        for(const [method,variant,lane] of [[leftMethod,leftSlamVariant,left],[rightMethod,slamVariant,right]]){
          const packet=receiverWire(both,method,lane);
          assert.deepEqual(packet,receiverWire(generate(lane),method,lane));
          if(variant==='motion')assert(!('slamAP' in packet));
          else assert.equal(packet.slamAP.ranges.length,t===1&&method===echo?0:6);
        }
      }
    }
  }
});

test('straight drives share physical trajectories with and without entrance APs on either side',()=>{
  for(const vehicles of [3,10])for(const speedProfile of ['native','variable']){
    const raw={...base,scene:'layered',wallSide:'upper',route:'straight',snapshots:100,vehicles,speedProfile,
      leftMethod:direct,rightMethod:direct,slamVariant:'motion',leftSlamVariant:'geometry'};
    const off=simulatorPageSettings(raw),g=createSceneGeometry(off);
    for(const apMode of ['single','shadow'])for(const leftSlamVariant of ['motion','geometry']){
      const input=simulatorPageSettings({...raw,apMode,leftSlamVariant,slamVariant:leftSlamVariant==='motion'?'geometry':'motion'});
      assert.equal(input.trajectory,'slam-layered-straight');
      assert.deepEqual(createSceneGeometry(input),g);
      const [left,right]=['echoSpline','guarded'].map(key=>comparisonLane(input,key).input);
      const [geometry,motion]=leftSlamVariant==='geometry'?[left,right]:[right,left];
      assert.equal(geometry.apMode,apMode);
      assert(!geometry.slamInitialHeading && !geometry.slamForwardOnly && !motion.apMode);
      for(const t of [1,100]){
        const {wire,truth}=generateSnapshot(input,g.spans,t,g.wallModel);
        assert(truth.p.every(([x])=>x>=-15));
        const measured=receiverWire(wire,direct,geometry);
        assert.equal(measured.slamAP.ranges.length,t===100 && apMode==='shadow'?0:2*vehicles);
        assert(measured.slamAP.ranges.every(row=>row[3]===1));
        assert.deepEqual(receiverWire(wire,direct,motion),receiverWire(generateSnapshot(off,g.spans,t,g.wallModel).wire,direct,motion));
      }
    }
  }
});

for(const mode of ['timed24','shadow24','shadow'])test(mode+' cache and public/DGX replays preserve timing and visibility across measurement blocks',async t=>{
  const raw=simulatorSettings({...base,scene:'layered',wallSide:'upper',route:'free',snapshots:100,
    leftMethod:direct,rightMethod:echo,apMode:mode});
  const {apMode,...physical}=normalizeInput(raw),geometry=createSceneGeometry(physical);
  const cache=createTruthCache({persistent:null,packaged:null}),prepare=createScenarioPreparer({cache});
  const uniform=await prepare({...raw,apMode:mode==='shadow'?'single':'uniform24'}),cached=await prepare(raw);
  assert.equal(cache.stats().generated,1);
  assert.deepEqual(uniform.wire[0],cached.wire[0]);
  if(mode==='timed24')assert.notDeepEqual(uniform.wire[1].slamAP,cached.wire[1].slamAP);
  else assert(cached.wire.at(-1).slamAP.ranges.length<uniform.wire.at(-1).slamAP.ranges.length);
  const transport=node=>async (_,req)=>{
    const {input,start,end}=JSON.parse(req.body);
    assert.deepEqual(input,physical);
    const frames=Array.from({length:end-start+1},(_,i)=>
      (node?generateSnapshot:generateTruthSnapshot)(input,geometry.spans,start+i,geometry.wallModel));
    const reply={start,end,frames,...(start===1?{geometry}:{})};
    return new Response(gzipSync(node?serialize(reply):JSON.stringify(reply)),{headers:{'x-echomap-protocol':'1'}});
  };
  const publicScene=await fetchPublicScene(raw,()=>{},transport(false));
  t.mock.method(globalThis,'fetch',transport(true));
  const nodeScene=await remoteScenario(raw,'http://127.0.0.1');
  for(const k of [1,12,24,99]){
    const reference=generateSnapshot(raw,geometry.spans,k+1,geometry.wallModel).wire;
    for(const scene of [cached,publicScene,nodeScene]){
      assert.deepEqual(scene.wire[k].slamAP,reference.slamAP);
      assert.deepEqual(Object.keys(scene.wire[k].slamAP),['ranges']);
      assert.deepEqual(scene.wire[k].slamDirectRanges,uniform.wire[k].slamDirectRanges);
    }
  }
});

test('public and Node physical responses acquire both requested surveys locally',async t=>{
  const raw={...base,seed:31,leftMethod:direct,rightMethod:echo};
  const input=normalizeInput(raw),geometry=createSceneGeometry(input);
  const transport=node=>async (_,req)=>{
    const packet=JSON.parse(req.body);
    assert.deepEqual(packet.input,input);
    assert(!('leftMethod' in packet.input || 'rightMethod' in packet.input));
    const frames=[1,2].map(k=>(node?generateSnapshot:generateTruthSnapshot)(input,geometry.spans,k,geometry.wallModel));
    const reply={start:1,end:2,frames,geometry};
    return new Response(gzipSync(node?serialize(reply):JSON.stringify(reply)),{headers:{'x-echomap-protocol':'1'}});
  };
  const expected=await generateScenario(raw);
  assert.deepEqual((await fetchPublicScene(raw,()=>{},transport(false))).wire,expected.wire);
  t.mock.method(globalThis,'fetch',transport(true));
  assert.deepEqual((await remoteScenario(raw,'http://127.0.0.1')).wire,expected.wire);
});
