import test from 'node:test';
import assert from 'node:assert/strict';
import {gzipSync} from 'node:zlib';
import {serialize} from 'node:v8';
import {createSceneGeometry,generateScenario,generateSnapshot,generateTruthSnapshot,normalizeInput} from '../../drf/scenario.mjs';
import {createScenarioPreparer} from '../../drf/prepare-scenario.mjs';
import {createTruthCache} from '../../drf/truth-cache.mjs';
import {receiverWire} from '../../drf/slam-measurements.mjs';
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
