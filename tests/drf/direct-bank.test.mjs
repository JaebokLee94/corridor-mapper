import {test} from 'node:test';
import assert from 'node:assert/strict';
import {bankPayload,directBankClient} from '../../drf/direct-bank.mjs';
import {simulatorSettings,experimentSettings} from '../../drf/experiment-settings.mjs';
import {createRunEngine} from '../../drf/run-engine.mjs';
import {echoProtocol} from '../../drf/echo-comparison.mjs';
import {generateScenario} from '../../drf/scenario.mjs';
import {recordedMethodName} from '../../drf/right-methods.mjs';

const config={scene:'layered',wallSide:'upper',snapshots:3,vehicles:3,seed:70,
  sigmaD:.4,sigmaP:0,lambda0:0,roughness:0,resolution:.6,rightMethod:'spline-slam-bank'};
const archivedSettings=raw=>experimentSettings({...simulatorSettings({...raw,rightMethod:'spline-slam-range'}),rightMethod:raw.rightMethod});
test('Archived Direct Bank C shares physical routes with Direct, but only the latter assumes forward motion',()=>{
  for(const route of [undefined,'straight','random'])for(const vehicles of [3,10]){
    const raw={...config,route,vehicles,snapshots:100};
    const bank=archivedSettings(raw),direct=simulatorSettings({...raw,rightMethod:'spline-slam-range'});
    assert.equal(bank.trajectory,direct.trajectory);
    assert.equal(bank.fleetMotionRevision,'independent-motion-v3');
    assert.equal(bank.slamInitialHeading,true);assert.ok(!bank.slamForwardOnly);
    assert.ok(!direct.slamInitialHeading);assert.equal(direct.slamForwardOnly,true);
    assert.deepEqual(simulatorSettings(JSON.parse(JSON.stringify(bank))),direct);
    assert.deepEqual(experimentSettings(bank),bank);
    const record=echoProtocol(bank).guarded;
    assert.match(recordedMethodName(record),/Direct Bank C/);
    assert.equal(record.parameters.forwardOnly,false);
    assert.equal(record.parameters.knownStartVehicles,'reference-only');
  }
  for(const other of [{vehicles:4},{snapshots:101},{wallSide:'lower'}])
    assert.throws(()=>experimentSettings({...config,...other}),/Direct Bank C needs/);
});
test('Only surveyed V1 and measured upper triangles cross the service boundary',()=>{
  const packet={t:1,slamAnchorStart:[1,2],slamAnchorHeadingRad:-.3,
    configs:[[1,2],[1,3],[2,3]].map(([i,j])=>({i,j,paths:[{dHat:9},{dHat:1}],get pHat_i(){throw Error('position read');}})),
    slamDirectRanges:[[1,2,5],[1,3,6],[2,3,7]].map(([i,j,dHat])=>({i,j,dHat}))};
  assert.deepEqual(bankPayload(3,[packet]),{n:3,anchor:[1,2],heading:-.3,d:[[5,6,7]],r:[[[1,9],[1,9],[1,9]]]});
  assert.throws(()=>bankPayload(3,[{...packet,slamAnchorHeadingRad:undefined}]),/heading/);
  assert.throws(()=>bankPayload(3,[{...packet,configs:packet.configs.slice().reverse()}]),/pair/);
});
test('Run and Step use requested prefixes, all-vehicle scoring and discontinuous wall readout',async t=>{
  const input=archivedSettings(config),scene=await generateScenario(input),lengths=[];
  const wall=Array(501).fill(null);
  wall.splice(0,8,[0,2],[1,2],null,[2,2],null,[3,2],[4,2],null);
  t.mock.method(globalThis,'fetch',async(url,options)=>{
    assert.equal(url,'http://127.0.0.1:9174/api/direct-bank');
    const payload=JSON.parse(options.body);
    assert.deepEqual(Object.keys(payload).sort(),['anchor','d','heading','n','r']);
    const T=payload.d.length;
    lengths.push(T);
    assert.equal(payload.heading,scene.wire[0].slamAnchorHeadingRad);
    assert.deepEqual(payload.d,scene.wire.slice(0,T).map(w=>w.slamDirectRanges.map(q=>q.dHat)));
    assert.deepEqual(payload.r,scene.wire.slice(0,T).map(w=>w.configs.map(c=>c.paths.map(p=>p.dHat).sort((a,b)=>a-b))));
    const positions=scene.truth.slice(0,T).map(z=>z.p.map(([x,y],i)=>[x+(i?0:3),y]));
    return Response.json({positions,wall,device:'cpu',model:'Direct-H33'});
  });
  for(const single of [false,true]){
    const events=[];
    const engine=createRunEngine({prepare:async()=>scene,emit:m=>events.push(m),
      createMethod:side=>{assert.equal(side,'echoSpline');return {step:()=>({candidates:[],curves:[],ms:0}),close(){}};},
      createFieldClient:()=>({step:({t})=>({t}),close(){}})});
    await engine.command({type:'start',requestId:7,input,single});
    if(single)for(const type of ['step','resume'])await engine.command({type,requestId:7});
    assert.equal(events.at(-1).mode,'done',events.at(-1).message);
    const frames=events.filter(m=>m.type==='method-frame' && m.side==='guarded');
    for(const {t,result,evaluation} of frames){
      assert.ok(Math.abs(evaluation.poseRmseM-Math.sqrt(3))<1e-9);
      if(single || t===3)assert.deepEqual(result.curves,[[[0,2],[1,2]],[[3,2],[4,2]]]);
      else {assert.deepEqual(result.curves,[]);assert.equal(evaluation.interpolation.rawMap.mapF1,undefined);}
    }
  }
  assert.deepEqual(lengths,[3,1,2,3]);
  const offline=directBankClient(3,()=>scene.wire,async()=>{throw Error('offline');});
  await assert.rejects(offline.step({t:1},3),/9174/);
});

test('Direct Predict keeps the Bank C input contract and rejects stale model replies',async()=>{
  const raw={...config,rightMethod:'spline-slam-predict'};
  const input=archivedSettings(raw);
  const {directPredict,...base}=input;
  assert.equal(directPredict,true);
  assert.deepEqual(base,archivedSettings(config));
  assert.deepEqual(experimentSettings(input),input);
  assert.deepEqual(simulatorSettings(JSON.parse(JSON.stringify(input))),simulatorSettings({...raw,rightMethod:'spline-slam-range'}));
  const record=echoProtocol(input).guarded;
  assert.equal(record.revision,'direct-predict-facet-dwell-6');
  for(const revision of ['direct-predict-20261210','direct-predict-lane-1','direct-predict-echo-motion-2','direct-predict-proposal-robust-4','direct-predict-measurement-history-5']){
    const saved={...record,revision,name:'Previously recorded Direct Predict'};
    assert.equal(recordedMethodName(saved),saved.name);
  }
  assert.match(recordedMethodName(record),/Direct Predict/);
  assert.deepEqual(record.parameters,echoProtocol(base).guarded.parameters);
  const packet={t:1,slamAnchorStart:[0,0],slamAnchorHeadingRad:0,
    configs:[[1,2],[1,3],[2,3]].map(([i,j])=>({i,j,paths:[]})),
    slamDirectRanges:[[1,2],[1,3],[2,3]].map(([i,j])=>({i,j,dHat:1}))};
  const send=async(url,options)=>{
    assert.equal(url,'http://127.0.0.1:9174/api/direct-predict');
    assert.deepEqual(JSON.parse(options.body),bankPayload(3,[packet]));
    return Response.json({model:'Direct-H33',device:'cpu'});
  };
  const client=directBankClient(3,()=>[packet],send,true);
  await assert.rejects(client.step({t:1},1),/does not provide Direct Predict/);
  const response={model:'Direct-Predict',device:'cpu',positions:[[[0,0],[1,0],[0,1]]],wall:Array(501).fill(null)};
  const fresh=directBankClient(3,()=>[packet],async()=>Response.json(response),true);
  await assert.rejects(fresh.step({t:1},1),/does not provide Direct Predict/);
  response.revision='measurement-history-5';
  await assert.rejects(fresh.step({t:1},1),/does not provide Direct Predict \(facet-dwell-6\)/);
  response.revision='facet-dwell-6';
  assert.deepEqual((await fresh.step({t:1},1)).estimatedPoses,response.positions[0]);
});
