import test from 'node:test';
import assert from 'node:assert/strict';
import { createSimulationServer } from '../../tools/simulation-server.mjs';

test('only receiver data reaches H33 and only its route accepts the Pages origin', async t => {
  const packet = {n:3, anchor:[1,-2], heading:0, d:[[1,2,3]], r:[[[20,21],[],[23]]]};
  let calls = 0;
  const service = await createSimulationServer({runBank:async payload => {
    calls++; assert.deepEqual(payload, packet); return {model:'Direct-H33'};
  }});
  const base = await service.listen(0);
  t.after(() => service.close());
  const origin = 'https://jaeboklee94.github.io', url = base + '/api/direct-bank';
  const post = (payload, site = origin) => fetch(url, {method:'POST',
    headers:{'Content-Type':'application/json',Origin:site}, body:JSON.stringify(payload)});
  const preflight = await fetch(url, {method:'OPTIONS', headers:{Origin:origin}});
  assert.equal(preflight.status, 204);
  assert.equal(preflight.headers.get('access-control-allow-origin'), origin);
  assert.equal((await fetch(base+'/api/jobs',{headers:{Origin:origin}})).status,403);
  assert.equal((await post(packet,'https://example.org')).status,403);
  for (const extra of [{seed:3},{route:'straight'},{x0:[1,2,3]},{d:[[1]]},{heading:null},{r:[[[0],[],[]]]}])
    assert.equal((await post({...packet,...extra})).status,400);
  const result = await post(packet);
  assert.equal(result.status,200);
  assert.equal((await result.json()).model,'Direct-H33');
  assert.equal(calls,1);
});

test('the prediction endpoint selects a fixed model without extending the sensor packet',async t=>{
  const packet={n:3,anchor:[0,0],heading:0,d:[[1,2,3]],r:[[[],[],[]]]};
  const service=await createSimulationServer({runBank:async (payload,signal,forecast)=>{
    assert.equal(forecast,true);
    assert.deepEqual(payload,packet);
    return {model:'Direct-Predict'};
  }});
  const base=await service.listen(0);
  t.after(()=>service.close());
  const post=(p,Origin='https://jaeboklee94.github.io')=>fetch(base+'/api/direct-predict',{
    method:'POST',headers:{Origin,'Content-Type':'application/json'},body:JSON.stringify(p)});
  assert.equal((await post({...packet,speed:2})).status,400);
  assert.equal((await post(packet,'https://example.org')).status,403);
  const result=await post(packet);
  assert.equal(result.status,200);
  assert.equal((await result.json()).model,'Direct-Predict');
});
