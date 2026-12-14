import { simulatorPageSettings } from '../../drf/experiment-settings.mjs';
import { EchoComparison,echoProtocol } from '../../drf/echo-comparison.mjs';
import test from 'node:test';
import assert from 'node:assert/strict';
import { setTimeout as delay } from 'node:timers/promises';
import { access, writeFile } from 'node:fs/promises';
import { dirname } from 'node:path';
import http from 'node:http';
import { createSimulationServer } from '../../tools/simulation-server.mjs';
import { encodePacket, decodePacket, createMessageEncoder, createMessageDecoder } from '../../drf/simulation-codec.mjs';
import { createRunEngine } from '../../drf/run-engine.mjs';
import { METHOD_PROTOCOL } from '../../drf/comparison.mjs';

const input = { scene: 'reference', vehicles: 2, snapshots: 3, grid: 100,
  roughness: 0, specular: false, lambda0: 0, cellStep: .2, seed: 42, sigmaP: .1, sigmaD: .1 };
const post = (base, path, value) => fetch(base + path, { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(value) });
async function ready(t, options) {
  const service = await createSimulationServer(options), base = await service.listen(0);
  t.after(() => service.close()); return { ...service, base };
}
async function waitFor(base, job, condition) {
  const deadline = Date.now() + 30000;
  while (Date.now() < deadline) {
    const response = await fetch(base + job.statusUrl), state = await response.json();
    assert.equal(response.status, 200, state.error);
    if (condition(state)) return state;
    if (state.status === 'failed') assert.fail(state.error);
    await delay(10);
  }
  assert.fail('Simulation did not reach the expected state');
}
async function readMessages(base, job, count) {
  const codec = createMessageDecoder(), messages = [];
  for (let seq = 1; seq <= count; seq++) messages.push(codec.decode(await (await fetch(`${base}${job.messagesUrl}/${seq}`)).arrayBuffer()));
  return messages;
}

test('binary transport preserves typed-array bits and nonfinite metrics', () => {
  const values = new Float32Array([0, -0, 1 / 3, Infinity, -Infinity, NaN]);
  const result = decodePacket(encodePacket({ values, other: new Float64Array([Math.PI]), missing: null, bad: NaN }));
  assert.deepEqual(new Uint8Array(result.values.buffer), new Uint8Array(values.buffer));
  assert.equal(result.other[0], Math.PI); assert.equal(result.missing, null); assert.ok(Number.isNaN(result.bad));
  assert.throws(() => decodePacket(new Uint8Array([255, 0, 0, 0])), /Truncated/);
});

test('diagnostic deltas retain causal history without repeating earlier arrays', () => {
  const encoder = createMessageEncoder(), decoder = createMessageDecoder();
  function frame(ratios, t) {
    const diagnostics = { ratios, diffuseCounts: Array.from({ length: t }, (_, i) => i), predictedCounts: Array(t).fill(1), theoremMean: .5 },
      guarded = { diagnostics, precision: null }, baseline = { diagnostics, precision: 1 };
    return { type: 'frame', next: t, frame: { t, Dbar: new Float32Array([1, 2]),
      candidates: [{ id: 1 }], methods: { guarded: { candidates: [{ id: 1 }] }, baseline: { candidates: [] } } },
      evaluation: { ...guarded, methods: { guarded, baseline } } };
  }
  const first = decoder.decode(encoder.encode(frame([1, 2], 1)));
  const packed = encoder.encode(frame([1, 2, 3], 2)), raw = decodePacket(packed);
  assert.deepEqual(Array.from(raw.$evaluation.samples.ratios.values), [3]);
  assert.equal(raw.$evaluation.samples.ratios.base, 2);
  const second = decoder.decode(packed);
  assert.deepEqual(Array.from(first.evaluation.diagnostics.ratios), [1, 2]);
  assert.deepEqual(second.evaluation.diagnostics.ratios.filter(x => x > 1), [2, 3]);
  assert.equal(JSON.stringify(first.evaluation.diagnostics.ratios), '[1,2]');
  assert.equal(first.frame.candidates, first.frame.methods.guarded.candidates);
  assert.equal(first.evaluation.diagnostics, first.evaluation.methods.baseline.diagnostics);
  assert.throws(() => { first.evaluation.diagnostics.ratios.push(4); }, /read-only/);
  assert.throws(() => decoder.decode(packed), /out-of-order/);
});

test('local service rejects foreign origins, DNS rebinding, non-JSON and private paths', async t => {
  const { base } = await ready(t);
  const health=await (await fetch(base + '/api/health')).json();
  assert.equal(health.schema, 'echomap-server/1');
  assert.equal(health.freeRouteRevision, 'wide-bends-v1');
  assert.equal(health.drivePastEnds, true);
  assert.equal(health.echoRegistrationRevision, 'echo-hypotheses-20261214');
  assert.deepEqual(health.echoRegistrationRevisions, [health.echoRegistrationRevision, 'echo-window-20261214', 'echo-register-20261214']);
  assert.equal(health.freeSlamRevision, 'free-range-20261213');
  assert.equal(health.geometrySlamRevision, 'geometry-pairs-spans-20261214');
  assert.equal(health.driveSlamRevision, 'drive-sensors-spans-20261214');
  assert.equal(health.slamEchoOnly, false);
  assert(!health.rightMethods.includes('spline-slam'));
  assert.deepEqual(health.apModes,['single','shadow']);
  assert.equal(health.slamRangeOnly, true);
  assert.equal(health.slamAlgorithmRevision, 'cooperative-echo-gaps-20261207');
  for(const id of ['wmp','spline-cnn-fast','drive-slam','drive-slam-survey'])assert.ok(health.rightMethods.includes(id),`Advertised method: ${id}`);
  assert.equal(health.rightMethods.includes('spline-cnn'),false,'Retired CNN is not an active server method');
  const hostileHost = await new Promise((resolve, reject) => {
    http.get(base + '/api/health', { headers: { Host: 'attacker.example' } }, response => { response.resume(); resolve(response.statusCode); }).on('error', reject);
  });
  assert.equal(hostileHost, 403);
  assert.equal((await fetch(base + '/api/health', { headers: { Origin: 'https://attacker.example' } })).status, 403);
  assert.equal((await fetch(base + '/api/jobs', { method: 'POST', body: '{}' })).status, 415);
  assert.equal((await fetch(base + '/.git/config')).status, 404);
  assert.equal((await post(base, '/api/jobs', { input: { sigmaD: 0 } })).status, 400);
  assert.equal((await post(base, '/api/jobs', { mode: 'sweep', jobs: [] })).status, 400);
});

test('cross-site top-level viewer entry works without opening API or iframe access', async t => {
  const { base } = await ready(t);
  const status = (path, headers) => new Promise((resolve, reject) => {
    http.get(base + path, { headers }, response => { response.resume(); resolve(response.statusCode); }).on('error', reject);
  });
  const navigation = { 'Sec-Fetch-Site': 'cross-site', 'Sec-Fetch-Mode': 'navigate', 'Sec-Fetch-Dest': 'document' };
  assert.equal(await status('/drf.html', navigation), 200);
  assert.equal(await status('/', navigation), 200);
  assert.equal(await status('/api/health', navigation), 403);
  assert.equal(await status('/api/jobs', navigation), 403);
  assert.equal(await status('/drf.html', { ...navigation, 'Sec-Fetch-Dest': 'iframe' }), 403);
  assert.equal(await status('/drf.html', { ...navigation, 'Sec-Fetch-Mode': 'cors' }), 403);
  assert.equal(await status('/drf.html', { ...navigation, Host: 'attacker.example' }), 403);
  assert.equal(await status('/drf.html', { ...navigation, Origin: 'https://attacker.example' }), 403);
});

test('job finishes without any browser/event consumer; late reconnect recovers identical frames', async t => {
  const { base } = await ready(t), response = await post(base, '/api/jobs', { input });
  assert.equal(response.status, 201); const job = await response.json();
  // No event stream exists while this actual Node worker computes.
  const state = await waitFor(base, job, value => value.status === 'done');
  const messages = await readMessages(base, job, state.seq), frames = messages.filter(value => value.type === 'frame');
  assert.deepEqual(frames.map(value => value.next), [1, 2, 3]);
  for(const side of ['echoSpline','guarded']){
    const early=messages.filter(m=>m.type==='method-frame'&&m.side===side);
    assert.deepEqual(early.map(m=>m.t),[1,2,3]);
    for(const m of early){
      const paired=frames[m.t-1];
      assert.ok(messages.indexOf(m)<messages.indexOf(paired));
      assert.deepEqual(m.result,paired.frame.methods[side]);
    }
  }
  assert.deepEqual(messages.find(value => value.type === 'prepared').protocol, echoProtocol(input), 'late reconnect must retain the worker implementation protocol');
  const expected = [];
  await createRunEngine({ emit: message => { if (message.type === 'frame') expected.push(message); } }).command({ type: 'start', input, requestId: 1 });
  for (let i = 0; i < frames.length; i++) {
    assert.deepEqual(frames[i].frame.Dbar, expected[i].frame.Dbar);
    assert.deepEqual(frames[i].frame.betaHat, expected[i].frame.betaHat);
    assert.equal(frames[i].evaluation.recall, expected[i].evaluation.recall);
  }
  const abort = new AbortController(), stream = await fetch(`${base}${job.eventsUrl}?after=${state.seq - 1}`, { signal: abort.signal });
  const reader = stream.body.getReader(), first = new TextDecoder().decode((await reader.read()).value);
  assert.match(first, new RegExp(`id: ${state.seq}`)); assert.match(first, /event: notice/); abort.abort();
});

test('both trained SLAM variants survive server normalization, worker setup and replay on both routes',async t=>{
  const {base}=await ready(t);
  const rightMethod='spline-slam-range';
  for(const route of ['random','free'])for(const slamVariant of ['geometry','motion']){
    const request=simulatorPageSettings({...input,scene:'layered',wallSide:'upper',route,vehicles:3,specular:true,
      rightMethod,slamVariant,speedProfile:'variable',slamForwardOnly:true,slamInitialHeading:true});
    // Direct API submissions without the page's variant metadata use the same free-drive default.
    if(route==='free' && slamVariant==='geometry'){delete request.slamVariant;delete request.slamModel;}
    const response=await post(base,'/api/jobs',{input:request});
    assert.equal(response.status,201);
    const job=await response.json();
    const state=await waitFor(base,job,value=>value.status==='done');
    const messages=await readMessages(base,job,state.seq);
    const {scenario,protocol}=messages.find(m=>m.type==='prepared');
    assert.equal(scenario.input.trajectory,'slam-layered-'+route);
    assert.equal(scenario.input.freeRouteRevision,request.freeRouteRevision);
    assert.equal(scenario.input.drivePastEnds,true);
    assert.equal(scenario.wallModel.drivePastEnds,true);
    assert.equal(scenario.input.speedProfile,'variable');
    assert.equal(scenario.input.slamVariant,slamVariant);
    assert(protocol.guarded.training && protocol.guarded.training!=='None');
    assert.match(protocol.guarded.name,slamVariant==='geometry'?/Geometry only/:/Motion prior/);
    assert.equal(protocol.guarded.parameters.forwardOnly,slamVariant==='motion');
    assert.equal(protocol.guarded.parameters.knownInitialHeading,false);
    assert.equal(protocol.guarded.parameters.useDirectRanges,true);
    assert.equal(messages.filter(m=>m.type==='frame').length,request.snapshots);
  }
});

test('new comparison and sweep jobs reject retired receiver IDs on either side',async t=>{
  const {base}=await ready(t);
  for(const side of ['rightMethod','leftMethod']){
    const retired={...input,[side]:'spline-slam'};
    for(const body of [{input:retired},{mode:'sweep',jobs:[input,retired]}]){
      const response=await post(base,'/api/jobs',body);
      assert.equal(response.status,400);
      assert.match((await response.json()).error,/retired/);
    }
  }
  assert.deepEqual((await (await fetch(base+'/api/jobs')).json()).jobs,[]);
});

test('new server jobs reject retired AP bursts before scheduling',async t=>{
  const {base}=await ready(t);
  const cfg=simulatorPageSettings({scene:'layered',route:'free',wallSide:'upper',vehicles:3,snapshots:100,
    rightMethod:'spline-slam-range',slamVariant:'geometry',apMode:'single',sigmaD:.4});
  for(const apMode of ['uniform24','timed24','shadow24']){
    const response=await post(base,'/api/jobs',{input:{...cfg,apMode}});
    assert.equal(response.status,400);
    assert.match((await response.json()).error,/one range per vehicle and AP/);
  }
  assert.deepEqual((await (await fetch(base+'/api/jobs')).json()).jobs,[]);
});

test('comparison jobs validate camera bounds and archive the requested field on the original lattice', async t => {
  const { base } = await ready(t), viewBounds = [-6, 12, -3, 6];
  for (const invalid of [null, [0, 1, 0], [1, 0, 0, 1], [0, 1, 0, '1'], [1e300, 1.1e300, 0, 1]]) {
    assert.equal((await post(base, '/api/jobs', { input, viewBounds: invalid })).status, 400);
  }
  assert.equal((await post(base, '/api/jobs', { input, viewBounds: [-1500, 1500, -1500, 1500] })).status, 413);
  assert.deepEqual((await (await fetch(base + '/api/jobs')).json()).jobs, []);
  const response = await post(base, '/api/jobs', { input, viewBounds });
  assert.equal(response.status, 201);
  const job = await response.json(), state = await waitFor(base, job, value => value.status === 'done');
  assert.deepEqual(state.viewBounds, viewBounds);
  assert.equal(Object.hasOwn(state.input, 'viewBounds'), false);
  const messages = await readMessages(base, job, state.seq);
  const prepared = messages.find(message => message.type === 'prepared');
  assert.deepEqual(prepared.viewBounds, viewBounds);
  assert.deepEqual(prepared.grid.domain, [0, 60, 0, 30]);
  const frames = messages.filter(message => message.type === 'frame');
  assert.equal(frames.length, input.snapshots);
  for (const { frame } of frames) {
    assert.deepEqual(frame.grid.domain, viewBounds);
    assert.deepEqual([frame.grid.nx, frame.grid.ny, frame.grid.dx, frame.grid.dy], [30, 30, .6, .3]);
    assert.equal(frame.Dbar.length, 900);
    assert.equal(frame.betaHat.length, 900);
  }
});

test('single-step, one active job, explicit cancellation and next job are independent of connection lifetime', async t => {
  const { base } = await ready(t), job = await (await post(base, '/api/jobs', { input, single: true })).json();
  await waitFor(base, job, state => state.status === 'paused' && state.next === 1);
  assert.equal((await post(base, '/api/jobs', { input })).status, 409);
  await post(base, `${job.statusUrl}/command`, { type: 'step' });
  await waitFor(base, job, state => state.status === 'paused' && state.next === 2);
  await post(base, `${job.statusUrl}/command`, { type: 'cancel' });
  const cancelled = await waitFor(base, job, state => state.status === 'cancelled');
  await post(base, `${job.statusUrl}/command`, { type: 'resume' }); await delay(30);
  assert.equal((await (await fetch(base + job.statusUrl)).json()).seq, cancelled.seq);
  const next = await (await post(base, '/api/jobs', { input })).json();
  await waitFor(base, next, state => state.status === 'done');
});

test('server owns complete sweep dispatch with no browser client and keeps per-seed outputs', async t => {
  const { base } = await ready(t, { sweepWorkers: 2 });
  const job = await (await post(base, '/api/jobs', { mode: 'sweep', jobs: [input, { ...input, seed: 43 }, { ...input, seed: 44 }] })).json();
  const state = await waitFor(base, job, value => value.status === 'done');
  const messages = await readMessages(base, job, state.seq), results = messages.filter(value => value.type === 'sweep-result');
  assert.deepEqual(results.map(value => value.id).sort(), [0, 1, 2]);
  assert.equal(state.next, 3); assert.equal(state.total, 3);
  assert.ok(results.every(value => value.result.methods.guarded && value.result.methods.echoSpline && !value.result.final));
});

test('simultaneous submissions cannot bypass the single-active-job limit', async t => {
  const { base } = await ready(t);
  const responses = await Promise.all([post(base, '/api/jobs', { input, single: true }), post(base, '/api/jobs', { input, single: true })]);
  assert.deepEqual(responses.map(value => value.status).sort(), [201, 409]);
});

test('result storage ceiling terminates work and reports failure instead of filling disk', async t => {
  const { base } = await ready(t, { maxJobBytes: 1024 });
  const job = await (await post(base, '/api/jobs', { input })).json();
  const state = await waitFor(base, job, value => value.status === 'failed');
  assert.match(state.error, /storage limit/);
  const messages = await readMessages(base, job, state.seq);
  assert.equal(messages.at(-1).type, 'error'); assert.ok(state.bytes < 2048);
});

test('a failed disk write permanently stops queued result publication, including an already queued done', async t => {
  let firstDirectory, rejectWrite;
  const writes = [], blockedWrite = new Promise((_, reject) => { rejectWrite = reject; });
  t.after(() => rejectWrite(new Error('Release injected write barrier during test cleanup')));
  const { base } = await ready(t, { writePacket: async (path, bytes) => {
    writes.push(path);
    if (!firstDirectory) { firstDirectory = dirname(path); return blockedWrite; }
    return writeFile(path, bytes);
  } });
  const first = await (await post(base, '/api/jobs', { input })).json();
  // A new job is admitted only after the first worker has emitted its terminal
  // status. Its first write remains blocked, so all first-job packets, including
  // "done", are now behind the deliberately failing write in the storage queue.
  let second; const deadline = Date.now() + 30000;
  while (!second && Date.now() < deadline) {
    const response = await post(base, '/api/jobs', { input });
    if (response.status === 201) second = await response.json();
    else { assert.equal(response.status, 409); await delay(10); }
  }
  assert.ok(second, 'First worker should finish independently of pending disk I/O');
  rejectWrite(Object.assign(new Error('Injected disk full'), { code: 'ENOSPC' }));
  const failed = await waitFor(base, first, state => state.status === 'failed');
  await waitFor(base, second, state => state.status === 'done');
  const final = await (await fetch(base + first.statusUrl)).json();
  assert.equal(failed.seq, 0); assert.equal(final.status, 'failed'); assert.equal(final.seq, 0);
  assert.match(final.error, /Injected disk full/);
  assert.equal(writes.filter(path => dirname(path) === firstDirectory).length, 1,
    'No already queued packet may be written after the first storage failure');
});

test('completed storage retention is bounded and removed on shutdown', async t => {
  const completedTtlMs = 60_000;
  const service = await createSimulationServer({ completedTtlMs }), base = await service.listen(0);
  try {
    const job = await (await post(base, '/api/jobs', { input: { ...input, snapshots: 1 } })).json();
    const done = await waitFor(base, job, value => value.status === 'done');
    // GET runs cleanup. Move only the retention clock after real worker completion.
    t.mock.timers.enable({ apis: ['Date'], now: done.completedAt + completedTtlMs - 1 });
    assert.deepEqual((await (await fetch(base + '/api/jobs')).json()).jobs.map(value => value.id), [job.id]);
    t.mock.timers.tick(2);
    assert.deepEqual((await (await fetch(base + '/api/jobs')).json()).jobs, []);
  } finally { await service.close(); }
  await assert.rejects(access(service.storage));
});
