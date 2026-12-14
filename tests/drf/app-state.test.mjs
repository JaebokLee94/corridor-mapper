import {usesAP} from '../../drf/slam-measurements.mjs';
import {apLayouts,apLabel,apPlans,liveAPMode} from '../../drf/ap-ranges.mjs';
import {nearEchoRevision} from '../../drf/near-echo-revision.mjs';
import {closeFleetMotionRevision,freeRouteRevision} from '../../drf/paper-preset.mjs';
import {nearDirectRevision} from '../../drf/near-direct-revision.mjs';
import {upperEstimatorRevision,upperRouteRevision} from '../../drf/upper-route-revision.mjs';
import { slamMapFrame, slamMapBounds } from '../../drf/slam-map.mjs';
import {spatialInitializer} from '../../drf/echospline-spatial.mjs';
import { echoProtocol } from '../../drf/echo-comparison.mjs';
import test from 'node:test';
import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import vm from 'node:vm';
import { PAPER_DOMAIN, PAPER_SETTINGS } from '../../drf/paper-preset.mjs';
import { wallXRange } from '../../drf/wall-extent.mjs';
import { DEFAULT_INPUT, LAYERED_DOMAIN } from '../../drf/scenario.mjs';
import { comparisonLane, simulatorPageSettings as normalizeInput } from '../../drf/experiment-settings.mjs';
import { METHOD_PROTOCOL } from '../../drf/comparison.mjs';
import { LEGACY_RUN_PROTOCOL } from '../../drf/legacy-run-protocol.mjs';
import { interpolationResult } from '../../drf/interpolation-panel.mjs';
import { psptSnapshotCsv } from '../../drf/pspt-evaluate.mjs';
import { createDiagnosticView } from '../../drf/diagnostic-ui.mjs';
import { percentile } from '../../drf/statistics.mjs';
import { aggregateRuns } from '../../drf/sweep.mjs';

import { setMethodLabel } from '../../drf/method-label.mjs';
import { generalForwardRevision, upperForwardRevision, upperSlamRevision, layeredSlamMode, upperTrainedRevision, usesUpperTrainedSlam, slamAlgorithmRevision, rightMethods,slamVariantName,geometrySlamRevision,driveSlamRevision,freeSlamRevision,isFreeSlam,recordedMethodName, isDirectPredictRecord, activeRightMethods, canonicalRightMethod, isSplineSlam } from '../../drf/right-methods.mjs';

const source=readFileSync(process.env.DRF_APP_SOURCE || new URL('../../drf/app.mjs',import.meta.url),'utf8');
const section=(start,end)=>{
  const a=source.indexOf(start),b=source.indexOf(end,a+start.length);
  assert.ok(a>=0 && b>a,`Actual app source section: ${start}`);
  return source.slice(a,b);
};

// VM contexts do not inherit the browser's structuredClone global. Use the
// actual protocol view with the same metadata dependencies as the loaded app.
function attachProtocolView(context) {
  const nodes=new Map();
  Object.assign(context,{structuredClone,echoProtocol,METHOD_PROTOCOL,LEGACY_RUN_PROTOCOL});
  context.$ ??= id=>{if(!nodes.has(id))nodes.set(id,{});return nodes.get(id);};
  vm.runInContext(section('function renderThresholdProtocol','const fmt ='),context);
}

test('shared URLs preserve the exact seed and snapshot count across reloads; only unseeded visits randomise',()=>{
  const initial={...DEFAULT_INPUT,scene:'layered',seed:0xffffffff,vehicles:7,snapshots:80};
  for (const hostname of ['127.0.0.1','localhost','[::1]','jaeboklee94.github.io']) for (const hash of ['',`#v1=${encodeURIComponent(JSON.stringify(initial))}`,'#v1=invalid']) {
    const location={hash,hostname},filled=[],notices=[];let calls=0;
    const context=vm.createContext({location,$:()=>({}),DEFAULT_INPUT,PAPER_SETTINGS,spatialInitializer,normalizeInput,matchMedia:()=>({matches:false}),
      crypto:{getRandomValues:array=>{calls++;array[0]=1234567;return array;}},
      fillSettings:input=>filled.push({...input}),notice:text=>notices.push(text),
      history:{replaceState:(_,__,url)=>{location.hash=url;}}});
    vm.runInContext(section('const pageDefaults =','(globalThis.__drfOffline ?'),context);
    const value=filled.at(-1),restored=JSON.parse(decodeURIComponent(location.hash.slice(4)));
    assert.deepEqual(restored,value);
    assert.equal(calls,hash ? 0 : 1);
    assert.equal(value.seed,hash.includes('invalid') ? DEFAULT_INPUT.seed : hash ? initial.seed : 1234567);
    assert.equal(value.snapshots,hash && !hash.includes('invalid') ? 80 : PAPER_SETTINGS.snapshots);
    if(!hash){
      assert.equal(value.route,'free');
      assert.equal(value.freeRouteRevision,freeRouteRevision);
      assert.equal(value.drivePastEnds,true);
      assert.equal(value.speedProfile,'variable');
    }
    assert.equal(value.vehicles,hash && !hash.includes('invalid') ? 7 : hostname==='jaeboklee94.github.io' ? 10 : 3);
    assert.equal(notices.length,hash.includes('invalid') ? 1 : 0);
    vm.runInNewContext(section('const pageDefaults =','(globalThis.__drfOffline ?'),{...context,location});
    assert.deepEqual(filled.at(-1),value,'Reloading the resulting URL preserves all settings');
  }
});

test('bare visits accept the entire uint32 seed range while explicit seeds and reloads remain stable',()=>{
  const startup=section('const pageDefaults =','(globalThis.__drfOffline ?');
  for(const draw of [0,1,10,11,4294967290,0xffffffff]) {
    const location={hash:''},filled=[];let calls=0;
    const context={location,$:()=>({}),DEFAULT_INPUT,PAPER_SETTINGS,spatialInitializer,normalizeInput,matchMedia:()=>({matches:false}),
      crypto:{getRandomValues:array=>{calls++;array[0]=draw;return array;}},
      fillSettings:input=>filled.push({...input}),notice:message=>assert.fail(message),
      history:{replaceState:(_,__,url)=>{location.hash=url;}},
      prepare:()=>assert.fail('Arrival must not start a run'),runSweep:()=>assert.fail('Arrival must not start a sweep'),
      createWorker:()=>assert.fail('Arrival must not create a worker')};
    vm.runInNewContext(startup,context);
    const value=filled.at(-1);
    assert.equal(value.seed,draw);assert.equal(calls,1);
    vm.runInNewContext(startup,{...context});
    assert.deepEqual(filled.at(-1),value);assert.equal(calls,1,'Reload preserves the chosen seed');
  }
  for(const seed of [0,1,10,11,0xffffffff]) {
    const input={...DEFAULT_INPUT,seed},filled=[];
    vm.runInNewContext(startup,{location:{hash:`#v1=${encodeURIComponent(JSON.stringify(input))}`},$:()=>({}),DEFAULT_INPUT,PAPER_SETTINGS,spatialInitializer,normalizeInput,
      matchMedia:()=>({matches:false}),crypto:{getRandomValues:()=>assert.fail('Explicit seeds must not be replaced')},
      fillSettings:value=>filled.push({...value}),notice:message=>assert.fail(message),history:{replaceState(){}}});
    assert.equal(filled.at(-1).seed,seed);
  }
});

test('new SLAM runs require the matching solver revision and the selected sensors',()=>{
  const state={server:{independentMethods:true,rightMethods:['spline-slam','spline-slam-range','drive-slam','drive-slam-survey','wmp']}};
  const context=vm.createContext({state,isFreeSlam,freeSlamRevision,geometrySlamRevision,driveSlamRevision,nearEchoRevision,nearDirectRevision,closeFleetMotionRevision,upperEstimatorRevision,upperRouteRevision,generalForwardRevision,slamAlgorithmRevision,usesUpperTrainedSlam,upperSlamRevision,upperForwardRevision,upperTrainedRevision});
  vm.runInContext(section('function supportsServerRun','function renderExportControls'),context);
  const can=rightMethod=>context.supportsServerRun({rightMethod});
  assert.equal(can('wmp'),true);
  Object.assign(state.server,{slamEchoOnly:true,slamRangeOnly:true});
  for(const revision of [undefined,'older','future']){
    state.server.slamAlgorithmRevision=revision;
    assert.equal(can('spline-slam'),false);
    assert.equal(can('spline-slam-range'),false);
    assert.equal(can('wmp'),true);
  }
  state.server.slamAlgorithmRevision=slamAlgorithmRevision;
  const v3={scene:'layered',wallSide:'upper',vehicles:3,routeRevision:upperRouteRevision,rightMethod:'spline-slam'};
  state.server.routeRevision=upperRouteRevision;
  assert.equal(context.supportsServerRun(v3),false);
  state.server.upperEstimatorRevision=upperEstimatorRevision;
  assert.equal(context.supportsServerRun(v3),true);
  const free={...v3,route:'free',trajectory:'slam-layered-free'};
  assert.equal(context.supportsServerRun(free),false);
  const straight={...v3,route:'straight',slamModel:freeSlamRevision};
  assert.equal(context.supportsServerRun(straight),false);
  state.server.freeSlamRevision='stale';
  assert.equal(context.supportsServerRun(free),false);
  state.server.freeSlamRevision=freeSlamRevision;
  assert.equal(context.supportsServerRun(straight),true);
  assert.equal(context.supportsServerRun(free),true);
  const latest={...free,freeRouteRevision};
  assert.equal(context.supportsServerRun(latest),false);
  state.server.freeRouteRevision='outdated';
  assert.equal(context.supportsServerRun(latest),false);
  state.server.freeRouteRevision=freeRouteRevision;
  assert.equal(context.supportsServerRun(latest),true);
  const extended={...latest,drivePastEnds:true};
  assert.equal(context.supportsServerRun(extended),false);
  state.server.drivePastEnds=true;
  assert.equal(context.supportsServerRun(extended),true);
  for (const slamVariant of ['geometry','motion']) {
    const trained={...free,slamVariant};
    state.server.geometrySlamRevision='stale';
    assert.equal(context.supportsServerRun(trained),false);
    state.server.geometrySlamRevision=geometrySlamRevision;
    assert.equal(context.supportsServerRun(trained),true);
  }
  for(const rightMethod of ['drive-slam','drive-slam-survey']){
    const drive={...latest,rightMethod};
    for(const revision of [undefined,'stale',driveSlamRevision]){
      state.server.driveSlamRevision=revision;
      assert.equal(context.supportsServerRun(drive),revision===driveSlamRevision);
    }
  }
  const entrance={...latest,slamVariant:'geometry',apMode:'entry2'};
  state.server.apRanges=true;
  assert.equal(context.supportsServerRun(entrance),false);
  state.server.apModes=['fixed2','entry2'];
  assert.equal(context.supportsServerRun(entrance),true);
  const direct={...entrance,rightMethod:'spline-slam-range',apMode:'single'};
  state.server.apModes.push('single');
  assert.equal(context.supportsServerRun(direct),false);
  state.server.directAP=true;
  assert.equal(context.supportsServerRun(direct),true);
  const spaced={...v3,fleetMotionRevision:'spaced-curves-v1'};
  assert.equal(context.supportsServerRun(spaced),false);
  state.server.fleetMotionRevision=spaced.fleetMotionRevision;
  assert.equal(context.supportsServerRun(spaced),true);
  const near={...spaced,fleetMotionRevision:closeFleetMotionRevision};
  assert.equal(context.supportsServerRun(near),false);
  state.server.fleetMotionRevisions=[spaced.fleetMotionRevision,near.fleetMotionRevision];
  assert.equal(context.supportsServerRun(near),true);
  const ten={...near,vehicles:10,echoPoseRevision:nearEchoRevision};
  assert.equal(context.supportsServerRun(ten),false);
  state.server.nearEchoRevision=nearEchoRevision;
  assert.equal(context.supportsServerRun(ten),true);
  const nearDirect={...near,rightMethod:'spline-slam-range'};
  assert.equal(context.supportsServerRun(nearDirect),false);
  state.server.nearDirectRevision=nearDirectRevision;
  assert.equal(context.supportsServerRun(nearDirect),true);
  const registered={...nearDirect,route:'free',slamVariant:'motion',echoRegistrationRevision:'echo-register-20261214'};
  assert.equal(context.supportsServerRun(registered),false);
  state.server.echoRegistrationRevision=registered.echoRegistrationRevision;
  assert.equal(context.supportsServerRun(registered),true);
  const windowed={...registered,echoRegistrationRevision:'echo-window-20261214'};
  assert.equal(context.supportsServerRun(windowed),false);
  state.server.echoRegistrationRevision=windowed.echoRegistrationRevision;
  assert.equal(context.supportsServerRun(windowed),true);
  assert.equal(context.supportsServerRun(registered),false);
  const bank={...windowed,echoRegistrationRevision:'echo-hypotheses-20261214'};
  assert.equal(context.supportsServerRun(bank),false);
  state.server.echoRegistrationRevision=bank.echoRegistrationRevision;
  assert.equal(context.supportsServerRun(bank),true);
  assert.equal(context.supportsServerRun(windowed),false);
  state.server.echoRegistrationRevisions=[bank.echoRegistrationRevision,windowed.echoRegistrationRevision,registered.echoRegistrationRevision];
  assert.equal(context.supportsServerRun(windowed),true);
  assert.equal(context.supportsServerRun(registered),true);
  assert.equal(can('spline-slam'),true);
  assert.equal(can('spline-slam-range'),true);
  const upper={rightMethod:'spline-slam',scene:'paper-upper',trajectory:'slam-upper-varied',vehicles:3,snapshots:100};
  assert.equal(context.supportsServerRun(upper),false);
  state.server.upperTrainedRevision=upperTrainedRevision;
  assert.equal(context.supportsServerRun(upper),true);
  const forward={...upper,trajectory:'slam-upper-forward'};
  assert.equal(context.supportsServerRun(forward),false);
  state.server.upperForwardRevision=upperForwardRevision;
  assert.equal(context.supportsServerRun(forward),true);
  const modern={...upper,trajectory:'slam-general-forward',slamForwardOnly:true};
  assert.equal(context.supportsServerRun(modern),false);
  state.server.generalForwardRevision=generalForwardRevision;
  assert.equal(context.supportsServerRun(modern),true);
  assert.equal(context.supportsServerRun({...modern,rightMethod:'spline-slam-range'}),true);
  Object.assign(state.server,{slamEchoOnly:false,slamKnownStarts:true});
  assert.equal(can('spline-slam'),false);
  assert.equal(can('spline-slam-range'),true);
  Object.assign(state.server,{slamEchoOnly:true,slamRangeOnly:false});
  assert.equal(can('spline-slam'),true);
  assert.equal(can('spline-slam-range'),false);
});

test('retired SLAM, wall-GBDT and pair selector links migrate once while current method IDs remain unchanged',()=>{
  const startup=section('const pageDefaults =','(globalThis.__drfOffline ?');
  for(const id of ['spline-slam','spline-slam-range','pair-ridge','pair-gbdt','pair-extra-trees','gbdt']){
    const raw={...DEFAULT_INPUT,...PAPER_SETTINGS,seed:42,vehicles:7,rightMethod:id,splineInitializer:spatialInitializer};
    const location={hostname:'localhost',hash:'#v1='+encodeURIComponent(JSON.stringify(raw))};
    const filled=[],notices=[];
    const boot=()=>vm.runInNewContext(startup,{location,DEFAULT_INPUT,PAPER_SETTINGS,spatialInitializer,normalizeInput,
      crypto:{getRandomValues:()=>assert.fail('A saved seed must be preserved')},notice:text=>notices.push(text),
      fillSettings:input=>filled.push(input),history:{replaceState:(_,__,hash)=>{location.hash=hash;}}});
    boot();boot();
    const {rightMethod,...scene}=raw;
    const pair=id==='pair-ridge'||id==='pair-gbdt';
    const migrated=pair?{...raw,rightMethod:'pair-extra-trees'}:id==='gbdt'?scene:isSplineSlam(id)
      ?{...raw,rightMethod:'spline-slam-range',trajectory:'slam-layered-random',slamVariant:'geometry',slamModel:geometrySlamRevision}:raw;
    const expected={...migrated,scene:'layered',route:'random',routeRevision:'vehicle-paths-v3',fleetMotionRevision:closeFleetMotionRevision,wallLengthM:100,driveToWallEnd:true,driveFromEntrance:true,drivePastEnds:true};
    assert.deepEqual(filled.map(value=>({...value})),[expected,expected]);
    assert.deepEqual(JSON.parse(decodeURIComponent(location.hash.slice(4))),expected);
    assert.equal(notices.length,pair||['gbdt','spline-slam'].includes(id)?1:0);
    if(pair)assert.match(notices[0],/ExtraTrees/);
    if(id==='gbdt')assert.match(notices[0],/WM-P/);
  }
});

test('switching wall configurations preserves the current measurement and estimator settings in both directions',async()=>{
  const {JSDOM}=await import('jsdom');
  const {window}=new JSDOM(readFileSync(new URL('../../drf.html',import.meta.url),'utf8'),{url:'http://localhost/drf.html',runScripts:'outside-only'});
  try{
    const $=id=>window.document.getElementById(id),form=$('settings');
    Object.assign(window,{$,form,state:{frames:[]},DEFAULT_INPUT,PAPER_SETTINGS,spatialInitializer,normalizeInput,
      echoProtocol,canonicalRightMethod,isSplineSlam,usesUpperTrainedSlam,renderThresholdProtocol(){},notice(){},cancel(){},renderSweep(){}});
    Object.assign(window,{apLabel,liveAPMode,slamVariantName});
    window.eval(section('function fillSettings(','function createLocalWorker('));
    window.eval(section("$('wallConfiguration').onchange", "form.addEventListener('change', () => warmSelectedInput"));
    const input=normalizeInput({...DEFAULT_INPUT,wallSide:'upper',seed:234067508,snapshots:113,
      roughness:5,lambda0:7,resolution:.23,specular:false,rightMethod:'spline-cnn-fast',splineInitializer:'common-tangent'});
    const retired={...input};
    delete retired.route;
    window.fillSettings(retired);
    const selector=$('wallConfiguration');
    assert.equal(selector.value,'upper-free');
    assert.deepEqual({...window.settings()},input);
    for(const [value,scene,wallSide] of [['upper-straight','layered','upper'],['upper-free','layered','upper'],['both','layered','both'],['lower','layered','lower']]){
      selector.value=value;
      selector.dispatchEvent(new window.Event('change',{bubbles:true}));
      const expected={...input,scene,wallSide,fleetMotionRevision:wallSide==='upper'?closeFleetMotionRevision:'spaced-curves-v1',...(value==='upper-straight'?{route:'straight'}:{})};
      if(value==='upper-free'){
        expected.route='free';expected.freeRouteRevision=freeRouteRevision;
        delete expected.driveFromEntrance;delete expected.driveToWallEnd;
      }else delete expected.routeRevision;
      if(wallSide!=='upper')delete expected.route;
      assert.deepEqual(JSON.parse(decodeURIComponent(window.location.hash.slice(4))),expected);
      window.fillSettings(normalizeInput(expected));
      assert.equal(selector.value,value);
      assert.deepEqual({...window.settings()},expected);
      assert.equal($('wallGapNote').hidden,wallSide!=='both');
    }
    selector.value='upper-straight';
    selector.dispatchEvent(new window.Event('change',{bubbles:true}));
    const method=$('rightMethod'),straight=selector.querySelector('[value="upper-straight"]');
    method.value='spline-slam-range';
    method.dispatchEvent(new window.Event('change'));
    assert.equal(selector.value,'upper-straight');
    assert.equal(selector.selectedOptions[0].textContent,'Upper wall · straight route');
    assert.equal([...selector.options].filter(o=>!o.hidden && !o.disabled).length,4);
    const slam={...input,rightMethod:'spline-slam-range',trajectory:'slam-layered-straight',route:'straight',slamVariant:'geometry',slamModel:geometrySlamRevision};
    delete slam.routeRevision;
    assert.deepEqual({...window.settings()},slam);
    window.fillSettings(normalizeInput(JSON.parse(decodeURIComponent(window.location.hash.slice(4)))));
    assert.equal(selector.value,'upper-straight');
    method.value=input.rightMethod;
    method.dispatchEvent(new window.Event('change'));
    assert.equal(straight.hidden,false);
    assert.equal(straight.disabled,false);
    assert.equal(selector.value,'upper-straight');
    const {routeRevision,...regular}=input;
    assert.deepEqual({...window.settings()},{...regular,route:'straight'});
  }finally{window.close();}
});

test('archived random links keep their paths until a route, seed or new map is chosen',async()=>{
  const {JSDOM}=await import('jsdom');
  const {window}=new JSDOM(readFileSync(new URL('../../drf.html',import.meta.url),'utf8'),{url:'http://localhost/drf.html',runScripts:'outside-only'});
  try{
    const $=id=>window.document.getElementById(id),form=$('settings'),starts=[];
    Object.assign(window,{$,form,state:{frames:[],workers:[]},DEFAULT_INPUT,PAPER_SETTINGS,spatialInitializer,normalizeInput,
      echoProtocol,canonicalRightMethod,isSplineSlam,renderThresholdProtocol(){},notice(){},cancel(){},renderSweep(){},
      controls(){},currentHeatmapBounds:()=>null,createWorker:()=>({postMessage:msg=>starts.push(msg.input)}),fail:err=>{throw err;}});
    Object.assign(window,{apLabel,liveAPMode,slamVariantName});
    window.eval(section('function fillSettings(','function createLocalWorker(')+section('function replaceSeed()', 'function fail(')
      +section('function sceneViewKey(','let previewKey')+section("$('wallConfiguration').onchange", "form.addEventListener('change', () => warmSelectedInput")
      +section("$('newSeed').onclick","$('shareButton').onclick"));
    const change=field=>field.dispatchEvent(new window.Event('change',{bubbles:true}));
    const start=section('const pageDefaults =','(globalThis.__drfOffline ?');
    for(const route of ['free','random']){
      const archived=normalizeInput({...PAPER_SETTINGS,scene:'layered',route,routeRevision:upperRouteRevision,vehicles:3,seed:135,
        rightMethod:'spline-slam-range',slamVariant:'motion',splineInitializer:spatialInitializer});
      const restore=()=>{
        window.location.hash='v1='+encodeURIComponent(JSON.stringify(archived));
        window.eval(start);
        assert.equal($('wallConfiguration').value,'upper-free');
        assert.deepEqual({...window.settings()},archived);
        assert.equal(window.settings().freeRouteRevision,undefined);
        assert.equal(window.settings().drivePastEnds,route==='free'?undefined:true);
      };
      const checkCurrent=input=>{
        assert.equal(input.route,'free');
        assert.equal(input.freeRouteRevision,freeRouteRevision);
        assert.equal(input.drivePastEnds,true);
        assert.equal(input.slamVariant,'motion');
        assert.deepEqual(JSON.parse(decodeURIComponent(window.location.hash.slice(4))),{...input});
        assert.equal($('wallMatchingMethod'),null);
      };
      restore();
      change($('wallConfiguration'));
      checkCurrent(window.settings());
      assert.notEqual(window.sceneViewKey(archived),window.sceneViewKey(window.settings()));
      restore();
      form.elements.seed.value='10';change(form.elements.seed);
      checkCurrent(window.settings());
      restore();
      $('newSeed').click();
      checkCurrent(window.settings());
      assert.notEqual(window.settings().seed,archived.seed);
      restore();
      window.state.mode='idle';
      await window.prepare({newMap:true});
      checkCurrent(starts.at(-1));
      assert.notEqual(starts.at(-1).seed,archived.seed);
    }
  }finally{window.close();}
});

test('both SLAM modes keep free motion on startup, method changes and link replays',async()=>{
  const {JSDOM}=await import('jsdom');
  const {window}=new JSDOM(readFileSync(new URL('../../drf.html',import.meta.url),'utf8'),{url:'http://localhost/drf.html',runScripts:'outside-only'});
  try{
    const $=id=>window.document.getElementById(id),form=$('settings');
    Object.assign(window,{$,form,state:{frames:[]},DEFAULT_INPUT,PAPER_SETTINGS,spatialInitializer,normalizeInput,
      echoProtocol,canonicalRightMethod,isSplineSlam,usesUpperTrainedSlam,renderThresholdProtocol(){},notice(){},cancel(){},renderSweep(){}});
    Object.assign(window,{apLabel,liveAPMode,slamVariantName});
    window.eval(section('function fillSettings(','function createLocalWorker('));
    window.eval(section("$('wallConfiguration').onchange", "form.addEventListener('change', () => warmSelectedInput"));
    const start=section('const pageDefaults =','(globalThis.__drfOffline ?');
    window.eval(start);
    const selector=$('wallConfiguration'),seed=window.settings().seed;
    assert.equal(window.settings().slamVariant,undefined);
    assert.equal(selector.value,'upper-free');
    for(const speed of ['native','variable'])for(const method of ['spline-slam-range']){
      form.elements.speedProfile.value=speed;
      $('rightMethod').value=method;
      $('rightMethod').dispatchEvent(new window.Event('change'));
      const settings=window.settings();
      assert.equal(settings.slamVariant,'geometry');
      assert.equal(settings.route,'free');
      assert.equal(settings.trajectory,'slam-layered-free');
      assert.equal(settings.speedProfile??'native',speed);
      assert.equal(settings.rightMethod,method);
      assert.equal(settings.seed,seed);
      for(const key of ['slamForwardOnly','slamInitialHeading','directBank','directPredict','independentPoseRevision',
                        'echoPoseRevision','randomPoseReadoutRevision','randomWallReadoutRevision','mapCalibration','upperMapRevision'])
        assert.equal(settings[key],undefined,key);
      window.eval(start);
      assert.deepEqual({...window.settings()},{...settings});
      assert.equal(selector.value,'upper-free');
    }
    for(const {value} of selector.options){
      selector.value=value;
      selector.dispatchEvent(new window.Event('change',{bubbles:true}));
      for(const method of ['spline-slam-range']){
        $('rightMethod').value=method;
        $('rightMethod').dispatchEvent(new window.Event('change'));
        const input=window.settings(),receiver=echoProtocol(input).guarded;
        assert.equal(input.seed,seed);
        assert.equal(input.trajectory,'slam-layered-'+(value.startsWith('upper-')?value.slice(6):'forward'));
        assert.equal(input.slamModel,geometrySlamRevision);
        assert.equal(input.slamForwardOnly,undefined);
        assert.equal(receiver.revision,geometrySlamRevision+(input.apMode?'-direct-ap-1-single-ap15-gap40-recover':''));
        assert.ok(receiver.training && receiver.training!=='None');
        assert.equal(receiver.name,slamVariantName(method,'geometry',input.apMode?'2 APs':''));
        assert.equal(receiver.parameters.wallSide,input.wallSide);
        $('rightMethod').value=method+':motion';
        $('rightMethod').dispatchEvent(new window.Event('change',{bubbles:true}));
        const legacy=window.settings();
        assert.equal(legacy.seed,seed);
        assert.equal(legacy.trajectory,input.trajectory);
        assert.equal(legacy.slamVariant,'motion');
        assert.equal(echoProtocol(legacy).guarded.name,slamVariantName(method,'motion'));
        window.eval(start);
        assert.deepEqual({...window.settings()},{...legacy});
        assert.equal($('rightMethod').value,method+':motion');
        $('rightMethod').value=method;
        $('rightMethod').dispatchEvent(new window.Event('change',{bubbles:true}));
      }
    }
  }finally{window.close();}
});

test('SLAM model changes rerun completed measurements with the same seed and update the device picker',async()=>{
  const {JSDOM}=await import('jsdom');
  const {window}=new JSDOM(readFileSync(new URL('../../drf.html',import.meta.url),'utf8'),{url:'http://localhost/drf.html',runScripts:'outside-only'});
  try{
    const $=id=>window.document.getElementById(id),form=$('settings'),runs=[];
    Object.assign(window,{$,form,state:{frames:[{t:1}]},PAPER_SETTINGS,spatialInitializer,normalizeInput,echoProtocol,
      canonicalRightMethod,isSplineSlam,activeRightMethods,rightMethods,slamVariantName,
      renderThresholdProtocol(){},notice(){},cancel(){},renderSweep(){},prepare:()=>runs.push(window.settings())});
    Object.assign(window,{apLabel,liveAPMode,slamVariantName});
    window.eval(section('function fillSettings(','function createLocalWorker('));
    window.eval(section("$('wallConfiguration').onchange", "form.addEventListener('change', () => warmSelectedInput"));
    window.eval(section("for (const id of activeRightMethods) $('deviceBenchmarkMethods')","function renderDeviceBenchmark("));
    window.fillSettings(normalizeInput({...PAPER_SETTINGS,rightMethod:'spline-slam-range',seed:735,scene:'layered',wallSide:'upper',route:'free'}));
    const fire=(id,value)=>{$(id).value=value;$(id).dispatchEvent(new window.Event('change',{bubbles:true}));};
    fire('rightMethod','spline-slam-range:motion');
    const options=[...$('deviceBenchmarkMethods').options].filter(o=>isSplineSlam(o.value));
    assert.deepEqual(options.map(o=>o.text),['SLAM (Motion prior)','Drive SLAM','Drive SLAM + survey']);
    fire('rightMethod','wmp');
    assert.equal(window.settings().slamVariant,undefined);
    assert.deepEqual(options.map(o=>o.text),options.map(o=>slamVariantName(o.value)));
    for(const id of ['spline-slam-range']){
      fire('rightMethod',id+':motion');
      const input=window.settings();
      assert.equal(input.rightMethod,id);
      assert.equal(input.slamVariant,'motion');
      assert.equal($('rightMethod').selectedOptions[0].text,slamVariantName(id,'motion'));
      assert.deepEqual(JSON.parse(decodeURIComponent(window.location.hash.slice(4))),JSON.parse(JSON.stringify(input)));
      window.fillSettings(input);
      assert.equal($('rightMethod').value,id+':motion');
      fire('rightMethod',id);
      assert.equal(window.settings().slamVariant,'geometry');
    }
    assert.deepEqual(runs.map(r=>[r.rightMethod,r.slamVariant,r.seed,r.route]),[
      ['spline-slam-range','motion',735,'free'],[undefined,undefined,735,'free'],
      ['spline-slam-range','motion',735,'free'],['spline-slam-range','geometry',735,'free']
    ]);
  }finally{window.close();}
});

test('left and right selections rerun with the same wall, survive sharing and keep separate SLAM variants',async()=>{
  const {JSDOM}=await import('jsdom');
  const {window}=new JSDOM(readFileSync(new URL('../../drf.html',import.meta.url),'utf8'),{url:'https://example.org/drf.html',runScripts:'outside-only'});
  try{
    const $=id=>window.document.getElementById(id),form=$('settings'),runs=[];
    Object.assign(window,{$,form,state:{frames:[{t:1}]},DEFAULT_INPUT,PAPER_SETTINGS,spatialInitializer,normalizeInput,echoProtocol,
      apLayouts,apLabel,liveAPMode,usesAP,canonicalRightMethod,isSplineSlam,activeRightMethods,rightMethods,slamVariantName,
      renderThresholdProtocol(){},notice(){},cancel(){},renderSweep(){},prepare:()=>runs.push(window.settings())});
    Object.assign(window,{apLabel,liveAPMode,slamVariantName});
    window.eval(section('function fillSettings(','function createLocalWorker('));
    window.eval(section("$('wallConfiguration').onchange", "form.addEventListener('change', () => warmSelectedInput"));
    window.eval(section("$('shareButton').onclick","$('closeShare').onclick"));
    window.eval(section("for (const id of activeRightMethods) $('deviceBenchmarkMethods')","function renderDeviceBenchmark("));
    $('shareDialog').showModal=()=>{};
    const base=normalizeInput({...PAPER_SETTINGS,vehicles:10,snapshots:100,seed:3523063853,scene:'layered',wallSide:'upper',route:'free',
      speedProfile:'variable',sigmaM:4.2,deltaM:13,sigmaDGeometry:.65,deltaD:13,rightMethod:'pair-extra-trees'});
    window.fillSettings(base);
    const fire=(id,value)=>{$(id).value=value;$(id).dispatchEvent(new window.Event('change',{bubbles:true}));};
    for(const [left,right] of [['gat','vehicle-adaptive'],['vehicle-adaptive','echoSpline'],['vehicle-adaptive','vehicle-adaptive'],
      ['pair-extra-trees','echoSpline'],['wmp','pair-extra-trees'],
      ['pair-extra-trees','pair-extra-trees'],['spline-slam-range:motion','spline-slam-range'],['spline-slam-range','spline-slam-range'],
      ['spline-slam-range','echoSpline'],['spline-slam-range','spline-slam-range:motion'],
      ['drive-slam','spline-slam-range'],['spline-slam-range','drive-slam-survey'],
      ['drive-slam-survey','drive-slam'],['drive-slam','drive-slam-survey']]){
      const count=runs.length;
      fire('leftMethod',left);fire('rightMethod',right);
      assert.equal(runs.length,count+2);
      const input=runs.at(-1);
      assert.equal(input.leftMethod,left.split(':')[0]);assert.equal(input.rightMethod,right.split(':')[0]);
      for(const key of ['seed','route','speedProfile','sigmaM','deltaM','sigmaDGeometry','deltaD','vehicles','snapshots'])
        assert.equal(input[key],base[key]);
      const direct=[left,right].includes('spline-slam-range');
      assert.equal($('apModeField').hidden,!direct);
      if(direct){
        assert.equal(input.apMode,'single');
        assert.deepEqual([...form.elements.apMode.options].filter(o=>!o.hidden).map(o=>o.value),['off','single','shadow']);
        for(const [method,side] of [[left,'echoSpline'],[right,'guarded']])
          assert.equal(comparisonLane(input,side).input.apMode,method==='spline-slam-range'?'single':undefined);
      }
      if(left==='spline-slam-range' && right.endsWith(':motion')){
        assert.equal(input.apMode,'single');assert.equal(input.leftSlamVariant,'geometry');assert.equal(input.slamVariant,'motion');
        const options=[...$('deviceBenchmarkMethods').options].filter(o=>isSplineSlam(o.value));
        assert.deepEqual(options.map(o=>o.text),[slamVariantName('spline-slam-range','motion'),'Drive SLAM','Drive SLAM + survey']);
      }
      await $('shareButton').onclick();
      const saved=JSON.parse(decodeURIComponent(new URL($('shareLink').value).hash.slice(4)));
      assert.deepEqual(saved,{...input});
      window.eval(section('const pageDefaults =','(globalThis.__drfOffline ?'));
      assert.deepEqual({...window.settings()},saved);
      assert.equal($('leftMethod').value,left);assert.equal($('rightMethod').value,right);
      if(left==='pair-extra-trees' && right==='echoSpline'){
        assert(input.pairFitRevision);
        fire('leftMethod','echoSpline');
        const plain=window.settings();
        assert(!plain.leftMethod && !plain.pairFitRevision);
        assert.equal(plain.rightMethod,'echoSpline');
        assert.equal(echoProtocol(plain).echoSpline.name,'EchoSpline');
        fire('leftMethod',left);assert.deepEqual(window.settings(),input);
      }
    }
    fire('leftMethod','echoSpline');fire('rightMethod','wmp');
    for(const key of ['leftMethod','leftSlamVariant','rightMethod','slamVariant','apMode'])
      assert(!Object.hasOwn(window.settings(),key));
    const vehicles=form.elements.vehicles;
    const checkAdaptive=disabled=>{
      for(const id of ['leftMethod','rightMethod'])
        assert.equal($(id).querySelector('[value="vehicle-adaptive"]').disabled,disabled,id);
    };
    checkAdaptive(false);
    for(const n of [3,9,10]){
      vehicles.value=String(n);
      vehicles.dispatchEvent(new window.Event('change',{bubbles:true}));
      checkAdaptive(n!==10);
    }
    for(const wall of ['lower','both','upper-straight','upper-free']){
      fire('wallConfiguration',wall);
      checkAdaptive(!wall.startsWith('upper'));
    }
  }finally{window.close();}
});

test('server must support both chosen methods and the current pair revision',()=>{
  const input=normalizeInput({...PAPER_SETTINGS,scene:'layered',wallSide:'upper',route:'free',vehicles:10,snapshots:100,
    leftMethod:'pair-extra-trees',rightMethod:'echoSpline',splineInitializer:spatialInitializer});
  const server={...input,rightMethods:['pair-extra-trees','echoSpline'],layeredWallLengthM:100,freeSlamRevision,upperEstimatorRevision};
  const context=vm.createContext({state:{server},comparisonLane,isFreeSlam,freeSlamRevision,geometrySlamRevision,upperSlamRevision,
    upperTrainedRevision,upperForwardRevision,upperRouteRevision,upperEstimatorRevision,slamAlgorithmRevision});
  vm.runInContext(section('function serverSupportsMethod(', 'function renderExportControls'),context);
  assert.equal(context.serverSupportsMethod(input),false);
  server.selectableMethods=true;
  assert.equal(context.serverSupportsMethod(input),true);
  const version=server.pairFitRevision;delete server.pairFitRevision;
  assert.equal(context.serverSupportsMethod(input),false);
  server.pairFitRevision=version;server.rightMethods=['echoSpline'];
  assert.equal(context.serverSupportsMethod(input),false);
});

test('comparison CSV labels both sides and keeps the left SLAM pose and trajectory errors',async()=>{
  const nodes={},$=id=>nodes[id]??={};
  let blob;
  const state={
    protocol:{echoSpline:{id:'spline-slam',parameters:{poseInputs:'starts-and-echoes'}},guarded:{id:'echoSpline'}},
    frames:[{t:1,methods:{echoSpline:{ms:19},guarded:{ms:25}}}],
    evaluations:[{methods:{echoSpline:{poseRmseM:3.25},guarded:{}}}]
  };
  vm.runInNewContext(section("$('exportCsv').onclick", "$('exportPng').onclick"),{
    $,state,Blob,psptSnapshotCsv,isSplineSlam,download:file=>blob=file});
  $('exportCsv').onclick();
  const [header,left,right]=(await blob.text()).trim().split('\r\n').map(row=>row.split(','));
  const read=(row,key)=>row[header.indexOf(key)];
  assert.deepEqual(left.slice(0,2),['spline-slam','left']);
  assert.deepEqual(right.slice(0,2),['echoSpline','right']);
  assert.equal(read(left,'estimator_ms'),'19');assert.equal(read(right,'estimator_ms'),'25');
  for(const key of ['all_vehicle_position_rmse_m','trajectory_all_vehicle_position_rmse_m']){
    assert.equal(read(left,key),'3.25');assert.equal(read(right,key),'');
  }
});

test('fresh SLAM choices default to Strong and two entrance APs, while retired links retain compatible AP choices',async()=>{
  const {JSDOM}=await import('jsdom');
  const {window}=new JSDOM(readFileSync(new URL('../../drf.html',import.meta.url),'utf8'),{url:'http://localhost/drf.html',runScripts:'outside-only'});
  try{
    const $=id=>window.document.getElementById(id),form=$('settings'),ap=form.elements.apMode;
    Object.assign(window,{$,form,apLayouts,apLabel,liveAPMode,usesAP,state:{frames:[]},DEFAULT_INPUT,PAPER_SETTINGS,spatialInitializer,normalizeInput,echoProtocol,
      canonicalRightMethod,isSplineSlam,activeRightMethods,rightMethods,slamVariantName,
      renderThresholdProtocol(){},notice(){},cancel(){},renderSweep(){}});
    Object.assign(window,{apLabel,liveAPMode,slamVariantName});
    window.eval(section('function fillSettings(','function createLocalWorker('));
    window.eval(section("$('wallConfiguration').onchange", "form.addEventListener('change', () => warmSelectedInput"));
    const start=section('const pageDefaults =','(globalThis.__drfOffline ?');
    const fire=(target,value)=>{target.value=value;target.dispatchEvent(new window.Event('change',{bubbles:true}));};
    window.eval(start);
    assert.equal(form.elements.speedProfile.value,'variable');
    assert.equal($('rightMethod').value,'wmp');
    assert(!window.settings().apMode && ap.disabled);
    assert.equal($('wallMatchingMethod'),null);
    assert.doesNotMatch($('slamModelHelp').textContent,/Wall matching/);
    const label=()=>$('rightMethod').querySelector('[value="spline-slam-range"]').text;
    assert.equal(label(),'SLAM (Geometry only · 2 APs)');
    for(const menu of [$('leftMethod'),$('rightMethod')]){
      assert.deepEqual([...menu.options].filter(o=>o.value.startsWith('spline-slam')).map(o=>o.text),
        ['SLAM (Geometry only · 2 APs)','SLAM (Motion prior)']);
    }
    fire($('rightMethod'),'spline-slam-range');
    assert.deepEqual([...ap.options].map(o=>o.value),['off','single','shadow']);
    assert.equal(window.settings().apMode,'single');
    assert.equal(ap.selectedOptions[0].text,'2 APs');
    assert.deepEqual(apLayouts[ap.value],[[-15,10],[-15,-30]]);
    for(const value of ['off','shadow','single']){
      fire(ap,value);
      assert.equal(label(),value==='off'?'SLAM (Geometry only)':'SLAM (Geometry only · '+apLabel(value)+')');
      assert.equal($('left-directRangeMethod').text,label());
      assert.equal(echoProtocol(window.settings()).guarded.name,label());
      fire(form.elements.vehicles,'5');
      assert(ap.disabled && !window.settings().apMode);
      fire(form.elements.vehicles,'10');
      fire($('rightMethod'),'spline-slam-range:motion');
      assert(ap.disabled && !window.settings().apMode);
      fire($('rightMethod'),'spline-slam-range');
      assert.equal(ap.value,value);
      assert.equal(window.settings().apMode??'off',value);
    }
    assert.equal(ap.value,'single');
    window.eval(start);
    assert.equal(window.settings().apMode,'single');
    assert.equal(window.settings().rightMethod,'spline-slam-range');
    fire($('rightMethod'),'spline-slam-range');
    assert.equal(ap.value,'single');
    assert.equal(ap.selectedOptions[0].hidden,false);
    const raw={...PAPER_SETTINGS,scene:'layered',route:'free',rightMethod:'spline-slam',vehicles:3,seed:735};
    window.location.hash='v1='+encodeURIComponent(JSON.stringify({...raw,rightMethod:'spline-slam-range'}));
    window.eval(start);
    assert.equal(ap.value,'off');
    assert(!window.settings().apMode);
    for(const previous of [{apMode:'site6'},{slamVariant:'matching'},{}]){
      window.location.hash='v1='+encodeURIComponent(JSON.stringify({...raw,...previous}));
      window.eval(start);
      assert.equal(form.elements.speedProfile.value,'native');
      assert.equal($('rightMethod').value,'spline-slam-range');
      const input=window.settings();
      assert.equal(input.slamVariant,'geometry');
      assert.equal(input.seed,735);
      assert.equal(input.apMode,undefined);
      assert.equal(JSON.parse(decodeURIComponent(window.location.hash.slice(4))).slamVariant,'geometry');
    }
    for(const [old,expected] of [['uniform24','single'],['timed24','single'],['adaptive12','single'],['shadow24','shadow']]){
      window.location.hash='v1='+encodeURIComponent(JSON.stringify({...raw,leftMethod:'spline-slam-range',apMode:old}));
      window.eval(start);
      assert.equal(ap.value,expected);
      assert.equal(JSON.parse(decodeURIComponent(window.location.hash.slice(4))).apMode,expected);
      for(const side of ['echoSpline','guarded'])assert.equal(comparisonLane(window.settings(),side).input.apMode,expected);
    }
    window.location.hash='v1='+encodeURIComponent(JSON.stringify({...raw,leftMethod:'spline-slam',apMode:'fixed2'}));
    window.eval(start);
    assert.equal($('leftMethod').value,'spline-slam-range');
    assert.equal($('rightMethod').value,'spline-slam-range');
    assert.equal(ap.value,'off');
    assert.equal(window.settings().apMode,undefined);
    for(const mode of ['single','shadow','off']){
      fire(ap,mode);
      const input=window.settings();
      for(const side of ['echoSpline','guarded'])assert.equal(comparisonLane(input,side).input.apMode??'off',mode);
      if(mode==='shadow'){
        assert.equal(ap.selectedOptions[0].text,'2 APs · 85 m + LOS');
        for(const {parameters:p} of Object.values(echoProtocol(input))){
          assert.equal(p.requiresLineOfSight,true);
          assert.equal(p.maxAPRangeM,85);
          assert.equal(p.maxReadingsPerVehicle,2);
          assert.equal(p.readingsPerVisibleAP,1);
          assert.equal(p.meanReadingsPerVehicle,undefined);
        }
      }
    }
  }finally{window.close();}
});

test('a retired vehicle AP link keeps the survey settings and turns APs off',()=>{
  const raw={...PAPER_SETTINGS,scene:'layered',wallSide:'upper',route:'free',rightMethod:'spline-slam',
    vehicles:3,seed:451,speedProfile:'variable',apMode:'mobile'};
  const location={hostname:'localhost',hash:'#v1='+encodeURIComponent(JSON.stringify(raw))},notices=[];
  vm.runInNewContext(section('const pageDefaults =','(globalThis.__drfOffline ?'),{
    location,DEFAULT_INPUT,PAPER_SETTINGS,spatialInitializer,normalizeInput,liveAPMode,fillSettings(){},
    notice:text=>notices.push(text),history:{replaceState:(_,__,hash)=>{location.hash=hash;}}});
  const saved=JSON.parse(decodeURIComponent(location.hash.slice(4)));
  assert.equal(saved.seed,451);
  assert.equal(saved.speedProfile,'variable');
  assert(!('apMode' in saved));
  assert.match(notices[0],/APs are off/);
});

test('AP controls follow the selected receiver, speed and supported scene, including shared links',async()=>{
  const {JSDOM}=await import('jsdom');
  const {window}=new JSDOM(readFileSync(new URL('../../drf.html',import.meta.url),'utf8'),{url:'http://localhost/drf.html',runScripts:'outside-only'});
  try{
    const $=id=>window.document.getElementById(id),form=$('settings'),ap=form.elements.apMode;
    Object.assign(window,{$,form,apLayouts,apLabel,liveAPMode,usesAP,state:{frames:[]},PAPER_SETTINGS,spatialInitializer,normalizeInput,echoProtocol,
      canonicalRightMethod,isSplineSlam,renderThresholdProtocol(){},notice(){},cancel(){},renderSweep(){}});
    const modes=['single','shadow'];
    assert.deepEqual([...ap.options].map(o=>o.value),['off',...modes]);
    assert.equal(ap.querySelector('[value="single"]').textContent,apLabel('single'));
    Object.assign(window,{apLabel,liveAPMode,slamVariantName});
    window.eval(section('function fillSettings(','function createLocalWorker('));
    window.eval(section("$('wallConfiguration').onchange", "form.addEventListener('change', () => warmSelectedInput"));
    const change=(el,value)=>{el.value=value;el.dispatchEvent(new window.Event('change',{bubbles:true}));};
    for(const route of ['free','straight'])for(const vehicles of [3,10])for(const speedProfile of ['native','variable']){
      window.fillSettings(normalizeInput({...PAPER_SETTINGS,scene:'layered',wallSide:'upper',route,rightMethod:'spline-slam-range',vehicles,speedProfile}));
      assert(!ap.disabled && !$('apModeField').hidden);
      assert(!('apMode' in window.settings()));
      for(const mode of modes){
        change(ap,mode);
        const saved=JSON.parse(decodeURIComponent(window.location.hash.slice(4)));
        assert.equal(saved.apMode,mode);
        assert.equal(saved.route,route);
        assert.equal(saved.trajectory,route==='straight'?'slam-layered-straight':'slam-layered-free');
        assert.equal(saved.speedProfile??'native',speedProfile);
        window.fillSettings(normalizeInput(saved));
        assert.equal(ap.value,mode);
      }
      change(ap,'single');
      change($('wallConfiguration'),route==='straight'?'upper-free':'upper-straight');
      assert.equal(window.settings().apMode,'single');
      assert.equal(window.settings().speedProfile??'native',speedProfile);
      for(const [target,value] of [[$('rightMethod'),'spline-slam-range:motion'],
          [form.elements.vehicles,'5'],[form.elements.snapshots,'99'],[$('wallConfiguration'),'lower']]){
        const original=target.value;
        change(ap,'single');
        change(target,value);
        assert($('apModeField').hidden && ap.disabled);
        assert(!('apMode' in window.settings()));
        change(target,original);
      }
    }
  }finally{window.close();}
});

test('switching comparison methods preserves the random route without route commentary',async()=>{
  const {JSDOM}=await import('jsdom');
  const {window}=new JSDOM(readFileSync(new URL('../../drf.html',import.meta.url),'utf8'),{runScripts:'outside-only'});
  try{
    const $=id=>window.document.getElementById(id),form=$('settings');
    Object.assign(window,{$,form,state:{frames:[]},PAPER_SETTINGS,spatialInitializer,normalizeInput,echoProtocol,canonicalRightMethod,isSplineSlam,usesUpperTrainedSlam,renderThresholdProtocol(){}});
    Object.assign(window,{apLabel,liveAPMode,slamVariantName});
    window.eval(section('function fillSettings(','function createLocalWorker('));
    window.eval(section("$('rightMethod').addEventListener('change'", "$('computeDevice').addEventListener"));
    window.fillSettings(normalizeInput({...PAPER_SETTINGS,rightMethod:'spline-slam-range',seed:15}));
    for(const id of ['spline-slam-range','wmp','pair-extra-trees']){
      $('rightMethod').value=id;$('rightMethod').dispatchEvent(new window.Event('change'));
      const settings=window.settings(),curved=isSplineSlam(id);
      assert.equal(settings.trajectory,curved?'slam-layered-random':undefined);
      assert.equal(settings.seed,15);
      assert.equal($('wallConfiguration').selectedOptions[0].textContent,'Upper wall · random');
      assert.equal($('slamRouteNote'),null);
      assert.equal($('regularRouteHelp'),null);
      assert.equal($('slamRouteHelp'),null);
    }
  }finally{window.close();}
});

test('shared SLAM links preserve the route without a forward motion or heading prior and preserve unrelated settings',async()=>{
  const {JSDOM}=await import('jsdom');
  const {window}=new JSDOM(readFileSync(new URL('../../drf.html',import.meta.url),'utf8'),
    {url:'file:///example/drf.html',runScripts:'outside-only'});
  try{
    const $=id=>window.document.getElementById(id),form=$('settings'),state={frames:[]};
    Object.assign(window,{$,form,state,PAPER_SETTINGS,spatialInitializer,normalizeInput,echoProtocol,
      canonicalRightMethod,isSplineSlam,isFreeSlam,usesUpperTrainedSlam,layeredSlamMode,notice(){},cancel(){},renderSweep(){},renderThresholdProtocol(){}});
    Object.assign(window,{apLabel,liveAPMode,slamVariantName});
    window.eval(section('function fillSettings(','function createLocalWorker('));
    window.eval(section("$('wallConfiguration').onchange","form.addEventListener('change', () => warmSelectedInput"));
    window.eval(section("$('shareButton').onclick","$('closeShare').onclick"));
    $('shareDialog').showModal=()=>{};
    const base={...PAPER_SETTINGS,vehicles:3,rightMethod:'spline-slam-range',seed:77};
    assert.equal(form.elements.trajectory,undefined);
    assert.equal(form.elements.slamInitialHeading,undefined);
    for(const oldRoute of ['slam-upper-forward','slam-upper-varied','slam-curved']){
      for(const oldHeading of [false,true]){
        window.fillSettings(normalizeInput({...base,trajectory:oldRoute,slamInitialHeading:oldHeading}));
        const current=window.settings();
        assert.equal(current.trajectory,'slam-layered-random');assert.equal(current.slamForwardOnly,undefined);assert.equal(current.slamModel,geometrySlamRevision);
        assert.ok(!Object.hasOwn(current,'slamInitialHeading'));
        await $('shareButton').onclick();
        const link=new URL($('shareLink').value),saved=JSON.parse(decodeURIComponent(link.hash.slice(4)));
        assert.equal(saved.trajectory,'slam-layered-random');assert.equal(saved.seed,77);
        assert.ok(!Object.hasOwn(saved,'slamInitialHeading'));
        assert.deepEqual({...normalizeInput(saved)},{...current});
      }
    }
    for(const rightMethod of ['spline-slam','spline-slam-range'])for(const slamVariant of ['geometry','motion']){
      window.fillSettings(normalizeInput({...base,scene:'layered',wallSide:'upper',route:'free',speedProfile:'variable',rightMethod,slamVariant}));
      const current=window.settings();
      await $('shareButton').onclick();
      const saved=JSON.parse(decodeURIComponent(new URL($('shareLink').value).hash.slice(4)));
      assert.deepEqual(saved,{...current});
    }
    for(const [vehicles,snapshots,route] of [[10,100,'slam-layered-random'],[10,101,'slam-layered-random'],[7,100,'slam-layered-random'],[3,2,'slam-layered-random']]){
      window.fillSettings(normalizeInput({...base,vehicles,snapshots}));
      assert.equal(window.settings().trajectory,route);
      assert.equal(window.settings().slamForwardOnly,undefined);
      assert.equal(window.settings().slamModel,geometrySlamRevision);
      assert.ok(!Object.hasOwn(window.settings(),'slamInitialHeading'));
    }
  }finally{window.close();}
});

test('local computation defaults to the browser and uses the server only when explicitly requested',async()=>{
  const {JSDOM}=await import('jsdom');
  const html=readFileSync(new URL('../../drf.html',import.meta.url),'utf8');
  for (const [base,server,usesServer] of [
    ['http://127.0.0.1:9174/drf.html',true,false],
    ['http://127.0.0.1:9174/drf.html?interpolation=off',true,false],
    ['http://127.0.0.1:9174/drf.html?interpolation=off&compute=browser',true,false],
    ['http://127.0.0.1:9174/drf.html?interpolation=off&compute=server',true,true],
    ['https://example.org/drf.html?compute=browser',false,false],
    ['https://example.org/drf.html?compute=server',false,false],
    ['file:///path/drf.html?compute=browser',true,false],
    ['file:///path/drf.html?compute=server',true,false],
  ]) {
    const dom=new JSDOM(html,{url:base+'#first',runScripts:'outside-only'});
    try {
      const w=dom.window,doc=w.document;
      if(server)doc.querySelector('meta[name="echomap-compute"]').content='server';
      const actual=w.eval(section('const serverPage =','if (useComputeServer) {')+'useComputeServer');
      assert.equal(actual,usesServer);
    } finally { dom.window.close(); }
  }
});

test('old CNN URLs migrate once to the current model and extended drive, preserving noise and device settings',async()=>{
  const {JSDOM}=await import('jsdom');
  const previous=Object.freeze({...DEFAULT_INPUT,...PAPER_SETTINGS,seed:0xffffffff,vehicles:7,snapshots:80,
    sigmaD:.7,sigmaM:9.3,deltaM:7,sigmaDGeometry:2.78,deltaD:2,rightMethod:'spline-cnn',
    computeDevice:'cpu',echoBackend:'gpu',echoKnotM:4,echoSupportM:6,splineInitializer:'range-rate',cnnResidualWeight:.4,cnnMapStride:3});
  const {window}=new JSDOM(readFileSync(new URL('../../drf.html',import.meta.url),'utf8'),
    {url:'http://localhost/drf.html#v1='+encodeURIComponent(JSON.stringify(previous)),runScripts:'outside-only'});
  try{
    const $=id=>window.document.getElementById(id),notices=[],protocols=[];
    Object.assign(window,{$,form:$('settings'),state:{protocol:null},DEFAULT_INPUT,PAPER_SETTINGS,spatialInitializer,normalizeInput,canonicalRightMethod,isSplineSlam,usesUpperTrainedSlam,echoProtocol,
      renderThresholdProtocol:value=>protocols.push(value),notice:message=>notices.push(message)});
    window.crypto.getRandomValues=()=>assert.fail('A shared seed must not be replaced');
    Object.assign(window,{apLabel,liveAPMode,slamVariantName});
    window.eval(section('function fillSettings(','function createLocalWorker(')+section('const pageDefaults =','(globalThis.__drfOffline ?'));
    const restored=JSON.parse(decodeURIComponent(window.location.hash.slice(4)));
    assert.deepEqual(restored,{...previous,scene:'layered',route:'random',routeRevision:'vehicle-paths-v3',fleetMotionRevision:closeFleetMotionRevision,wallLengthM:100,rightMethod:'spline-cnn-fast',driveToWallEnd:true,driveFromEntrance:true,drivePastEnds:true});
    assert.deepEqual({...window.settings()},restored);
    assert.equal($('rightMethod').selectedOptions[0].textContent,'EchoSpline-CNN (Rugged Wall Recovery)');
    assert.equal(protocols.at(-1).guarded.id,'spline-cnn-fast');
    assert.equal(notices.length,1);assert.match(notices[0],/이전 EchoSpline-CNN.*현재 EchoSpline-CNN/);
    window.eval(section('const pageDefaults =','(globalThis.__drfOffline ?'));
    assert.equal(notices.length,1,'An already migrated URL needs no further migration notice');
    assert.deepEqual(JSON.parse(decodeURIComponent(window.location.hash.slice(4))),restored);
    assert.equal(previous.rightMethod,'spline-cnn');
    const version=$('settings').elements.splineInitializer;
    assert.equal(version.value,'range-rate');
    version.value=spatialInitializer;
    assert.equal(window.settings().splineInitializer,spatialInitializer);
    assert.equal(window.settings().seed,previous.seed);
  }finally{window.close();}
});

test('method selectors expose only active methods and filling saved settings preserves the stored input and protocol',async()=>{
  const {JSDOM}=await import('jsdom');
  const {window}=new JSDOM(readFileSync(new URL('../../drf.html',import.meta.url),'utf8'),{runScripts:'outside-only'});
  try{
    const $=id=>window.document.getElementById(id),input=Object.freeze({...DEFAULT_INPUT,...PAPER_SETTINGS,rightMethod:'spline-cnn',seed:42});
    const protocol=echoProtocol(input);protocol.guarded.name='EchoSpline-CNN';
    Object.freeze(protocol.guarded);Object.freeze(protocol);
    const before=JSON.stringify({input,protocol}),state={protocol,scenario:{input}};
    Object.assign(window,{$,form:$('settings'),state,PAPER_SETTINGS,spatialInitializer,canonicalRightMethod,isSplineSlam,usesUpperTrainedSlam,activeRightMethods,rightMethods,slamVariantName,recordedMethodName,
      renderThresholdProtocol:()=>assert.fail('Filling controls must not overwrite historical protocol metadata')});
    Object.assign(window,{apLabel,liveAPMode,slamVariantName});
    window.eval(section('function fillSettings(','function settings()'));
    window.fillSettings(input);
    assert.equal($('rightMethod').value,'spline-cnn-fast');assert.equal($('settings').elements.seed.value,'42');
    assert.equal(state.protocol,protocol);assert.equal(state.scenario.input,input);
    const version=$('settings').elements.splineInitializer;
    version.value='range-rate';window.fillSettings(input);
    assert.equal(version.value,protocol.echoSpline.parameters.initializer);
    assert.equal(JSON.stringify({input,protocol}),before);
    for(const id of ['leftMethod','rightMethod'])
      assert.deepEqual([...$(id).options].filter(option=>!option.value.includes(':')).map(option=>option.value),['echoSpline',...activeRightMethods]);
    window.eval(section('for (const id of activeRightMethods)', 'function renderDeviceBenchmark('));
    assert.deepEqual([...$('deviceBenchmarkMethods').options].filter(option=>Object.hasOwn(rightMethods,option.value)).map(option=>option.value),activeRightMethods);
    for(const id of ['leftMethod','rightMethod','deviceBenchmarkMethods']){
      assert.equal($(id).querySelector('option[value="spline-cnn"]'),null);
      assert.equal($(id).querySelector('option[value="spline-cnn-fast"]').textContent,id!=='deviceBenchmarkMethods'?'EchoSpline-CNN (Rugged Wall Recovery)':'EchoSpline-CNN');
    }
    const archived=Object.freeze({...input,leftMethod:'pair-ridge',rightMethod:'pair-gbdt'});
    state.scenario.input=archived;
    state.protocol=echoProtocol(archived);
    const saved=JSON.stringify(state.protocol);
    window.fillSettings(archived);
    for(const id of ['leftMethod','rightMethod'])assert.equal($(id).value,'pair-extra-trees');
    assert.equal(state.protocol.echoSpline.id,'pair-ridge');
    assert.equal(state.protocol.guarded.id,'pair-gbdt');
    assert.equal(JSON.stringify(state.protocol),saved);
  }finally{window.close();}
});

test('retired local Direct links reopen silently on the browser Direct estimator',async()=>{
  const {JSDOM}=await import('jsdom');
  const {window}=new JSDOM(readFileSync(new URL('../../drf.html',import.meta.url),'utf8'),{url:'https://example.org/drf.html',runScripts:'outside-only'});
  try{
    const $=id=>window.document.getElementById(id),notices=[];
    Object.assign(window,{$,form:$('settings'),state:{protocol:null},DEFAULT_INPUT,PAPER_SETTINGS,spatialInitializer,normalizeInput,
      canonicalRightMethod,isSplineSlam,echoProtocol,renderThresholdProtocol(){},notice(message){notices.push(message);}});
    Object.assign(window,{apLabel,liveAPMode,slamVariantName});
    window.eval(section('function fillSettings(','function createLocalWorker('));
    const scene={...PAPER_SETTINGS,scene:'layered',vehicles:3,route:'random',splineInitializer:spatialInitializer};
    const current=normalizeInput({...scene,rightMethod:'spline-slam-range'});
    for(const old of [{rightMethod:'spline-slam-bank',route:undefined,trajectory:'slam-layered-forward'},{rightMethod:'spline-slam-predict'},
      {rightMethod:'spline-slam-range',directBank:true},
      {rightMethod:'spline-slam-range',directBank:true,directPredict:true}]){
      window.history.replaceState(null,'','#v1='+encodeURIComponent(JSON.stringify({...scene,...old,slamInitialHeading:true})));
      window.eval(section('const pageDefaults =','(globalThis.__drfOffline ?'));
      assert.deepEqual(JSON.parse(decodeURIComponent(window.location.hash.slice(4))),current);
      assert.deepEqual(notices,[]);
      assert.equal($('rightMethod').value,'spline-slam-range');
      assert.deepEqual({...window.settings()},current);
    }
  }finally{window.close();}
});

test('a mixed sweep and a new run stay on the browser when an old server has an active job',async()=>{
  const jobs=[{rightMethod:'wmp'},normalizeInput({...PAPER_SETTINGS,rightMethod:'spline-slam',vehicles:10})];
  const state={generation:1,server:{rightMethods:activeRightMethods,slamAlgorithmRevision,slamEchoOnly:true},sweepRuns:[]};
  const nodes=new Map(),calls=[];
  const $=id=>{if(!nodes.has(id))nodes.set(id,{});return nodes.get(id);};
  const context=vm.createContext({state,$,isFreeSlam,freeSlamRevision,geometrySlamRevision,slamAlgorithmRevision,usesUpperTrainedSlam,upperSlamRevision,upperForwardRevision,upperTrainedRevision,controls(){},renderSweep(){},
    connectComputeServer:async()=>({...state.server,job:{mode:'comparison',id:'earlier',status:'running'}}),setInterval:()=>1,clearInterval(){},
    startServerSweep:()=>assert.fail('An unsupported condition cannot run on this server'),
    startSweep:checked=>{calls.push(checked);return {promise:Promise.resolve({results:[],cancelled:false})};}});
  vm.runInContext(section('function serverSupportsMethod(', 'function renderExportControls')+
    section('async function requestedServerJob(', 'function replaceSeed')+section('async function runSweep(', "$('sweepButton').onclick"),context);
  assert.equal(await context.requestedServerJob('comparison',jobs.slice(1)),null);
  await context.runSweep(jobs);assert.deepEqual(calls,[jobs]);
});

test('saved previous-CNN sweeps use server resume even when the old method is no longer executable',async()=>{
  for(const status of ['done','cancelled']){
    const input=Object.freeze({...DEFAULT_INPUT,rightMethod:'spline-cnn',seed:42}),jobs=Object.freeze([input]);
    const protocol=Object.freeze({echoSpline:{name:'EchoSpline'},guarded:{id:'spline-cnn',name:'EchoSpline-CNN'}});
    const results=[{input,protocol}],savedSweep={id:'previous-cnn-sweep',mode:'sweep',status,next:1,jobs};
    const state={generation:1,server:{rightMethods:activeRightMethods,savedSweep},sweepRuns:[]},nodes=new Map(),calls=[];
    const $=id=>{if(!nodes.has(id))nodes.set(id,{});return nodes.get(id);};
    const context=vm.createContext({state,$,controls(){},renderSweep(){},setInterval:()=>1,clearInterval(){},
      requestedServerJob:()=>assert.fail('An explicit saved ID must not reconnect to a different job'),
      fillSettings:()=>assert.fail('Reading a saved sweep must not normalize its stored jobs'),
      startSweep:()=>assert.fail('Historical results must not be recomputed locally'),
      startServerSweep:(server,requested,onProgress,options)=>{
        calls.push(options);assert.equal(server,state.server);assert.equal(requested,jobs);
        assert.match($('sweepStatus').textContent,/Loading saved sweep/);
        onProgress({completed:1,total:1,results});
        return {promise:Promise.resolve({results,cancelled:status==='cancelled'})};
      }});
    vm.runInContext(section('async function runSweep(',"$('sweepButton').onclick")
      +section("$('loadSavedSweep').onclick",'const jsonValue ='),context);
    await $('loadSavedSweep').onclick();
    assert.equal(calls.length,1);assert.equal(calls[0].resumeId,savedSweep.id);
    assert.equal(state.sweepRuns,results);assert.equal(state.sweepRuns[0].input,input);assert.equal(state.sweepRuns[0].protocol,protocol);
    assert.equal(input.rightMethod,'spline-cnn');assert.equal(protocol.guarded.name,'EchoSpline-CNN');
    assert.match($('sweepStatus').textContent,/^(Complete|Cancelled) · 1 \/ 1 experiments$/);
  }
});

test('saved sweep chart and table labels distinguish previous and current CNN without rewriting protocol metadata',async()=>{
  const {JSDOM}=await import('jsdom');
  const {window}=new JSDOM(readFileSync(new URL('../../drf.html',import.meta.url),'utf8'),{pretendToBeVisual:true});
  try{
    const document=window.document,$=id=>document.getElementById(id),state={sweepRuns:[]},drawn=[];
    const context=vm.createContext({document,$,state,rightMethods,recordedMethodName,aggregateRuns,fmt:String,renderDiagnostics(){},
      drawSweep:(canvas,rows)=>drawn.push({canvas,rows}),
      setMathText:(node,parts)=>{node.textContent=parts.map(part=>typeof part==='string'?part:part.tex).join('');}});
    vm.runInContext(section('function renderSweep()', 'async function runSweep('),context);
    for(const [id,name,expected] of [['spline-cnn','EchoSpline-CNN','이전 EchoSpline-CNN'],['spline-cnn-fast','EchoSpline-CNN 고속 (실험)','EchoSpline-CNN']]){
      const protocol=Object.freeze({echoSpline:Object.freeze({name:'EchoSpline'}),guarded:Object.freeze({id,name})});
      const summary={precision:.8,recall:.7,p95:.3,offwall:.1};
      const runs=[{input:{seed:42,sigmaD:.4,roughness:0},protocol,methods:{echoSpline:{summary},guarded:{summary}}}];
      const before=JSON.stringify(runs);state.sweepRuns=runs;drawn.length=0;
      context.renderSweep();
      assert.equal($('sweepBaselineChart').previousElementSibling.textContent,expected);
      assert.equal($('sweepBaselineChart').getAttribute('aria-label'),expected+' observed recall');
      assert.deepEqual([...$('sweepTable').querySelectorAll('tbody tr td:first-child')].map(cell=>cell.textContent),['EchoSpline',expected]);
      assert.equal(drawn.find(item=>item.canvas.id==='sweepBaselineChart').rows[0].protocol,protocol.guarded);
      assert.equal(state.sweepRuns,runs);assert.equal(JSON.stringify(runs),before);assert.equal(protocol.guarded.name,name);
    }
  }finally{window.close();}
});

test('server page load remains idle for saved completed, active and paused comparisons or sweeps',async()=>{
  for (const job of [null,...['comparison','sweep'].flatMap(mode=>['done','running','paused','cancelled','failed'].map(status=>({id:'saved-job',mode,status,input:{seed:42},jobs:[{seed:42}]})))]) {
    const state={mode:'idle',frames:[],sweep:null},notices=[];
    const context=vm.createContext({state,document:{querySelector:()=>({content:'server'})},
      connectComputeServer:async()=>({job}),controls(){},notice:message=>notices.push(message),
      prepare:()=>assert.fail('Page load must not start or restore a comparison'),
      runSweep:()=>assert.fail('Page load must not start or restore a sweep'),
      fillSettings:()=>assert.fail('Saved job must not overwrite selected settings on page load'),
      $:()=>assert.fail('Page load must not open the sweep dialog'),
    });
    context.useComputeServer = true;
    vm.runInContext(section('if (useComputeServer) {','// Switching the displayed method'),context);
    await new Promise(resolve=>setImmediate(resolve));
    assert.equal(state.mode,'idle');assert.equal(state.frames.length,0);assert.equal(state.sweep,null);
    assert.equal(state.connecting,false);assert.equal(state.server.job,job);
    assert.match(notices.at(-1),/^Press /);
  }
});

test('explicit Run starts a new calculation after completion and reconnects only to an active comparison',async()=>{
  for (const status of ['done','cancelled','failed','running','paused']) {
    const selected={seed:7,snapshots:3},previous={seed:42,snapshots:120};let input=selected,queries=0;
    const state={server:{},mode:'idle',generation:0,workers:[]},created=[],posted=[],boundsCalls=[];
    const bounds=[-13,160,-40,55];
    const context=vm.createContext({state,location:{hash:''},controls(){},notice(){},
      currentHeatmapBounds:refresh=>{boundsCalls.push(refresh);return bounds;},
      connectComputeServer:async()=>{queries++;return {job:{id:'previous',mode:'comparison',status,input:previous}};},
      settings:()=>input,fillSettings:value=>{input=value;},cancel:()=>{state.generation++;},
      createWorker:(name,options)=>{created.push({name,...options});return {postMessage:message=>posted.push(message),terminate(){}};},
      fail:error=>{throw error;},
    });
    vm.runInContext(section('function serverSupportsMethod(', 'function renderExportControls')+section('async function requestedServerJob(','function fail('),context);
    assert.equal(queries,0);assert.deepEqual(created,[]);
    await context.prepare();
    const active=['running','paused'].includes(status);
    assert.equal(queries,1);assert.equal(created.length,1);assert.equal(created[0].resumeId,active?'previous':undefined);
    assert.equal(posted.length,1);assert.equal(posted[0].input,active?previous:selected);
    assert.deepEqual(boundsCalls,active?[]:[true]);
    assert.deepEqual(posted[0].viewBounds,active?undefined:bounds);
    assert.equal(Object.hasOwn(posted[0].input,'viewBounds'),false);
    assert.deepEqual(JSON.parse(decodeURIComponent(context.location.hash.slice(3))),active?previous:selected);
  }
});

test('New map & run draws a different seed and four valid wall settings, preserving all other settings', async()=>{
  const {JSDOM}=await import('jsdom');
  const {experimentSettings}=await import('../../drf/experiment-settings.mjs');
  const {window}=new JSDOM(readFileSync(new URL('../../drf.html',import.meta.url),'utf8'),{url:'http://localhost/drf.html?interpolation=extended',runScripts:'outside-only'});
  try {
    const doc=window.document, form=doc.getElementById('settings'), button=doc.getElementById('newMapRun');
    assert.equal(button.textContent,'New map & run');
    assert.equal(form.querySelector('.geometry-fields').closest('details').open,true);
    form.elements.vehicles.value='7';form.elements.snapshots.value='11';form.elements.sigmaD.value='0.7';
    form.elements.seed.value='4294967295';form.elements.specular.checked=false;
    doc.getElementById('showInterpolation').checked=true;doc.getElementById('interpolationKind').value='extended';
    let activeJob;const starts=[],notices=[];
    Object.assign(window,{$:id=>doc.getElementById(id),form,normalizeInput:experimentSettings,state:{server:{},workers:[],mode:'done'},
      connectComputeServer:async()=>({job:activeJob,rightMethods:activeRightMethods}),isFreeSlam,freeSlamRevision,geometrySlamRevision,usesUpperTrainedSlam,upperSlamRevision,upperForwardRevision,upperTrainedRevision,slamAlgorithmRevision,notice:text=>notices.push(text),controls(){},cancel(){},currentHeatmapBounds:()=>[-10,125,-30,40],
      createWorker:()=>({postMessage:msg=>starts.push(msg)}),fail:err=>{throw err;}});
    window.crypto.getRandomValues=array=>{array[0]=0xffffffff;return array;};
    window.eval(section('function sceneFormInput()', 'function createLocalWorker(')+section('function serverSupportsMethod(', 'function renderExportControls')+section('async function requestedServerJob(', 'function fail(')
      +section("$('runButton').onclick", "$('pauseButton').onclick"));
    const original=window.settings();
    window.Math.random=()=>0;
    activeJob={mode:'comparison',status:'running',id:'elsewhere'};
    await button.onclick();
    assert.equal(starts.length,0);assert.deepEqual({...window.settings()},original);
    assert.match(notices.at(-1),/already active/);
    activeJob=null;button.disabled=false;button.click();button.click();
    await new Promise(resolve=>setImmediate(resolve));
    const expected={...original,seed:0,sigmaM:0,deltaM:4,sigmaDGeometry:0,deltaD:1};
    assert.equal(starts.length,1);assert.equal(starts[0].type,'start');assert.equal(starts[0].single,false);
    assert.deepEqual({...starts[0].input},expected);assert.deepEqual({...window.settings()},expected);
    assert.deepEqual(JSON.parse(decodeURIComponent(window.location.hash.slice(4))),expected);
    assert.equal(window.location.search,'?interpolation=extended');
    assert.equal(doc.getElementById('showInterpolation').checked,true);
    assert.equal(doc.getElementById('interpolationKind').value,'extended');
    // From the previous minima, select the higher amplitude draw and the lower spacing draw.
    const draws=[.2,.8, .8,.7,.6,.5,.2,.3,.4, .2,.8];
    window.Math.random=()=>{assert.ok(draws.length);return draws.shift();};
    window.state.mode='done';
    await button.onclick();
    assert.deepEqual({...starts.at(-1).input},{...expected,seed:0xffffffff,sigmaM:9.7,deltaM:16,sigmaDGeometry:.61,deltaD:17});
    assert.equal(draws.length,0);
    const fields=[...form.querySelectorAll('.geometry-fields input')];
    for (const draw of [1-Number.EPSILON,1-Number.EPSILON,.371]) {
      const before=window.settings();
      window.Math.random=()=>draw;
      window.state.mode='idle';
      await button.onclick();
      const sent=starts.at(-1).input;
      assert.notEqual(sent.seed,before.seed);
      for (const field of fields) {
        assert.notEqual(field.valueAsNumber,before[field.name]);
        assert.ok(field.validity.valid);
        assert.equal(sent[field.name],field.valueAsNumber);
        if (before[field.name]===Number(field.min)) assert.equal(field.valueAsNumber,Number(field.max));
      }
      assert.deepEqual(JSON.parse(decodeURIComponent(window.location.hash.slice(4))),{...sent});
    }
  } finally {window.close();}
});

test('EchoSpline-CNN new wall draw assigns exactly half of its probability to the rugged geometry bands',async()=>{
  const {JSDOM}=await import('jsdom');
  const {window}=new JSDOM(readFileSync(new URL('../../drf.html',import.meta.url),'utf8'),{runScripts:'outside-only'});
  try {
    const form=window.document.getElementById('settings');window.form=form;
    window.eval(section('function randomizeWallGeometry(', 'async function prepare('));
    const fields=['sigmaM','deltaM','sigmaDGeometry','deltaD'];
    for(const rightMethod of ['spline-cnn','spline-cnn-fast'])for(const [scene,wallSide] of [['paper-upper','upper'],['layered','lower'],['layered','upper'],['layered','both']]){
      function drawGeometry(previous,draws) {
        const input={scene,wallSide,rightMethod};
        fields.forEach((key,i)=>{form.elements[key].value=String(previous[i]);});
        window.Math.random=()=>{assert.ok(draws.length);return draws.shift();};
        window.randomizeWallGeometry(input);
        assert.equal(draws.length,0);
        return fields.map(key=>{
          assert.ok(form.elements[key].validity.valid);assert.equal(input[key],form.elements[key].valueAsNumber);
          return input[key];
        });
      }
      const almostOne=1-Number.EPSILON;
      assert.deepEqual(drawGeometry([6,20,.33,4],[.5-Number.EPSILON,0,0,0,0]),[9,4,2.4,1]);
      assert.deepEqual(drawGeometry([9,4,2.4,1],[0,...Array(4).fill(almostOne)]),[12,10,3,2]);
      // Even the most rugged ordinary draw cannot overlap the four-dimensional rugged class.
      const samples=scene==='layered' && wallSide!=='both' ? 7 : 5;
      assert.deepEqual(drawGeometry([6,20,.33,4],[.5,almostOne,almostOne,...Array(samples).fill(0),almostOne,0]),[12,4,3,3]);
    }
  }finally{window.close();}
});

test('an explicit Run cannot duplicate or cancel a different active server job',async()=>{
  const state={server:{},mode:'idle'},notices=[];
  const context=vm.createContext({state,settings:()=>({}),controls(){},notice:message=>notices.push(message),
    connectComputeServer:async()=>({job:{id:'sweep',mode:'sweep',status:'running'}}),
    cancel:()=>assert.fail('Do not cancel a background sweep'),
    createWorker:()=>assert.fail('Do not create a competing comparison'),
    fail:error=>{throw error;},
  });
  vm.runInContext(section('function serverSupportsMethod(', 'function renderExportControls')+section('async function requestedServerJob(','function fail('),context);
  await context.prepare();
  assert.equal(state.mode,'idle');assert.equal(state.connecting,false);assert.match(notices.at(-1),/press Run sweep to reconnect/);
});

test('full runs and single steps send exactly one start command with the requested settings',async()=>{
  for (const [single,requested] of [[false,60],[true,60],[false,80]]) {
    const input={scene:'layered',seed:0xffffffff,vehicles:10,snapshots:requested,grid:150,band:4,perimeter:'exact'},posted=[],inspections=[];
    const state={generation:0,scenario:null,mode:'idle',workers:[]},location={hash:'#v1=old'};
    const worker={postMessage:message=>posted.push(message),terminate(){}};
    const bounds=[-35,135,-28,47];
    const context=vm.createContext({state,location,currentHeatmapBounds:refresh=>{assert.equal(refresh,true);return bounds;},
      updateHeatmapViewport:()=>assert.deepEqual(state.fieldViewBounds,bounds),
      settings:()=>({...input}),cancel:()=>{state.generation++;},controls(){},notice(){},
      createWorker:name=>{assert.equal(name,'run');return worker;},
      makeWorker:name=>({request:async message=>{inspections.push([name,message]);return {};}}),
      fail:error=>{throw error;},
    });
    attachProtocolView(context);
    vm.runInContext(section('async function prepare(','function fail(')+section('async function receiveRunMessage(','async function hashField('),context);
    await context.prepare({single});
    assert.equal(posted.length,1,'Starting the run must not dispatch any per-snapshot request');
    assert.equal(posted[0].type,'start');assert.equal(posted[0].requestId,state.generation);assert.equal(posted[0].single,single);
    assert.deepEqual(posted[0].viewBounds,bounds);
    assert.deepEqual({...posted[0].input},input,'Preserve seed, fleet size and requested run length');
    assert.deepEqual(JSON.parse(decodeURIComponent(location.hash.slice(3))),input);
    const scenario={input,domain:[0,80,-20,50]},grid={nx:150,ny:150,domain:scenario.domain};
    await context.receiveRunMessage({type:'prepared',requestId:state.generation,scenario,grid,viewBounds:bounds},state.generation);
    assert.deepEqual(state.fieldViewBounds,bounds);
    assert.deepEqual(state.protocol,LEGACY_RUN_PROTOCOL);
    assert.equal(state.scenario,scenario);assert.equal(state.grid,grid,'Use the grid supplied by the autonomous worker');
    assert.equal(state.generatedSnapshots,requested);assert.equal(state.measurementTotal,requested);
    assert.equal(state.valid,true);assert.equal(state.mode,'running');assert.equal(state.busy,true);
    assert.equal(posted.length,1,'Prepared notifications need no acknowledgement to continue');
    assert.equal(inspections.length,1);assert.equal(inspections[0][0],'eval');assert.equal(inspections[0][1].type,'init');
  }
});

test('actual lower-map buttons affect only their own camera',()=>{
  const nodes=new Map(),calls=[],$=id=>{if (!nodes.has(id)) nodes.set(id,{});return nodes.get(id);};
  const view=name=>({zoom:factor=>calls.push([name,'zoom',factor]),fit:()=>calls.push([name,'fit'])});
  vm.runInNewContext(section("for (const [prefix,view] of [['density'","$('aboutButton').onclick"),
    {$,densityMap:view('density'),contrastMap:view('contrast')});
  for (const prefix of ['density','contrast']) {
    $(prefix+'ZoomIn').onclick();$(prefix+'ZoomOut').onclick();$(prefix+'ResetView').onclick();
  }
  assert.deepEqual(calls,[['density','zoom',1.3],['density','zoom',1/1.3],['density','fit'],
    ['contrast','zoom',1.3],['contrast','zoom',1/1.3],['contrast','fit']]);
});

test('a new run uses the union of the two refreshed heatmap viewports without moving either camera',()=>{
  const draws=[];
  const pane=(id,edges)=>({canvas:{id},visibleBounds:null,paint(canvas,ratio){
    draws.push([canvas.id,ratio]);this.visibleBounds=edges;
  }});
  const densityMap=pane('density',[-48,91,2,61]), contrastMap=pane('contrast',[20,145,-67,32]);
  const context=vm.createContext({densityMap,contrastMap,window:{devicePixelRatio:2}});
  vm.runInContext(section('function currentHeatmapBounds(','function updateHeatmapViewport('),context);
  assert.equal(context.currentHeatmapBounds(),null);
  assert.deepEqual(Array.from(context.currentHeatmapBounds(true)),[-48,145,-67,61]);
  assert.deepEqual(draws,[['density',2],['contrast',2]]);
  assert.deepEqual(Array.from(context.currentHeatmapBounds()),[-48,145,-67,61]);
  assert.equal(draws.length,2);
});

test('actual preview geometry stays cached when the truth overlay is hidden',()=>{
  const truth={checked:true},input={scene:'layered',seed:1,sigmaM:6,deltaM:20,sigmaDGeometry:.33,deltaD:4};
  const walls=[[[0,6],[60,7]],[[0,24],[60,23]]],domain=[0,60,-20,50];
  let generated=0;const notices=[];
  const context=vm.createContext({state:{unshownSettings:{}},$:()=>truth,form:{elements:{namedItem:()=>({checked:true})}},
    FormData:class { *[Symbol.iterator]() { yield* Object.entries(input); } },
    normalizeInput:value=>value,notice:message=>notices.push(message),
    createSceneGeometry:value=>{generated++;if (!value.deltaD) throw new Error('Invalid spacing');return {walls,domain};}});
  vm.runInContext(section('function sceneFormInput()','function settings()')+section('function sceneViewKey(','function renderSelected('),context);
  const initial=context.previewWalls();
  truth.checked=false;assert.equal(context.previewWalls(),initial,'Hiding the preview must keep the scene extent');
  truth.checked=true;assert.equal(context.previewWalls(),initial);
  assert.equal(generated,1,'Layer toggles must reuse the scene, without regenerating it');
  input.sigmaDGeometry=.66;context.previewWalls();
  assert.equal(generated,2,'Changing geometry roughness must invalidate the preview');
  input.deltaD=0;
  assert.equal(context.previewWalls(),initial);
  assert.match(notices.at(-1),/Invalid spacing.*previous wall/);
  input.deltaD=7;context.previewWalls();
  assert.equal(generated,4,'Correcting the spacing regenerates the wall');
});

test('view reset preserves simulation, selection and replay, and clearing a run releases its results',async()=>{
  const nodes=new Map(),pending=new Map(),charts=new Map();let nextFrame=0,stoppedWorkers=0,cancelledSweeps=0,fitCalls=0;
  const document={body:{dataset:{}},createElement:()=>({}),querySelectorAll:()=>[]};
  const $=id=>{
    if (!nodes.has(id)) nodes.set(id,{id,value:'',textContent:'old snapshot value',checked:false,options:[],selectedOptions:[],classList:{toggle(){}},parentElement:{append(el){el.parentElement=this;}},setAttribute(){},
      ownerDocument:document,addEventListener(){},dataset:{},removeAttribute(){},replaceChildren(...options){this.options=options;}});
    return nodes.get(id);
  };
  const snapshots={value:'3'},elements=[snapshots];elements.namedItem=name=>name==='snapshots' ? snapshots : name==='wallSide' ? {value:'both'} : null;
  const form={elements};$('sweepSettings').elements=[];$('playbackSpeed').value='1';$('analysisDialog').open=true;
  const state={mode:'done',frames:[1,2,3].map(t=>({t,Q:t,admitted:t,rejected:0,ms:1})),evaluations:[{},{},{}],
    selected:3,next:3,busy:false,replay:false,frameTimes:[0,40,120],lastFrameAt:120,generation:0,valid:true,grid:{},
    scenario:{input:{snapshots:3},truth:[{configs:[]},{configs:[]},{configs:[]}],wire:[],walls:[]},
    workers:[{stop(){stoppedWorkers++;}}],sweep:{cancel(){cancelledSweeps++;}},sweepRuns:[{}]};
  const context=vm.createContext({state,$,form,rightMethods,slamVariantName,recordedMethodName,isDirectPredictRecord,activeRightMethods,isSplineSlam,slamMapFrame,slamMapBounds,setMethodLabel,performance:{now:()=>300},hoverGeneration:0,hoverTimer:0,replayFrame:0,
    runWorker:{},evalWorker:{},hoverWorker:{},DEFAULT_INPUT:{snapshots:60},pageDefaults:{snapshots:60,vehicles:3},PAPER_DOMAIN,URL,location:new URL('http://localhost/drf.html?interpolation=extended#old'),
    history:{replaceState(_state,_title,url){context.location=url;}},
    document,createDiagnosticView,wallXRange,interpolationResult,renderInterpolationPanel(){},setMathText:(node,parts)=>{node.textContent=parts.map(part=>typeof part==='string'?part:part.tex).join('');},
    map:{set(){},fit(){fitCalls++;}},baselineMap:{set(){},fit(){fitCalls++;}},densityMap:{set(){},fit(){fitCalls++;}},contrastMap:{set(){},fit(){fitCalls++;}},previewWalls:()=>[],previewKey:'',previewBounds:undefined,previewFleetBounds:undefined,previewDomain:undefined,previewDrivePastEnds:false,
    fmt:v=>Number.isFinite(v) ? String(v) : '—',percentile,
    requestAnimationFrame:fn=>{const id=++nextFrame;pending.set(id,fn);return id;},cancelAnimationFrame:id=>pending.delete(id),clearTimeout(){},
    drawComparisonHistory:(canvas,data)=>charts.set(canvas.id,data),drawHistogram:(canvas,data)=>charts.set(canvas.id,data),
    drawProfile:(canvas,data)=>charts.set(canvas.id,data),drawCounts:(canvas,a,b)=>charts.set(canvas.id,[a,b]),
    fillSettings:input=>{snapshots.value=String(input.snapshots);},renderSweep(){},notice:text=>{$('status').textContent=text;},
  });
  attachProtocolView(context);
  const viewReset=source.match(/^\$\('firstSnapshot'\)\.onclick = .*;$/m)?.[0];assert.ok(viewReset,'Actual view reset handler exists');
  vm.runInContext([
    section('function stopReplay()','async function prepare('),
    section('function sceneViewKey(','let previewKey')+section('function renderSelected(','// Sweep diagnostics'),
    section('// Sweep diagnostics','function replayTick('),
    section('async function receiveRunMessage(','async function hashField('),
    section('function replayTick(','$(\'runButton\').onclick'),viewReset,
  ].join('\n'),context);
  const assertViewOnly=()=>{
    const before={...state},beforeFit=fitCalls,queued=[...pending.keys()],replayFrame=context.replayFrame;
    const ui=[$('timeSlider').value,$('timeSlider').max,$('snapshotLabel').textContent,$('status').textContent,$('inspector').textContent,snapshots.value,context.location.hash];
    $('firstSnapshot').onclick();
    assert.equal(fitCalls-beforeFit,4,'Restore all four map cameras');
    assert.deepEqual(state,before,'Keep every simulation/selection/replay field unchanged');
    for (const key of ['frames','evaluations','scenario','grid','workers','sweep','sweepRuns']) assert.equal(state[key],before[key],`Preserve ${key} identity`);
    assert.deepEqual([...pending.keys()],queued,'Keep the queued replay/advance callbacks');
    assert.equal(context.replayFrame,replayFrame);
    assert.deepEqual([$('timeSlider').value,$('timeSlider').max,$('snapshotLabel').textContent,$('status').textContent,$('inspector').textContent,snapshots.value,context.location.hash],ui,'Preserve the current readout, settings and progress notice');
    assert.equal(stoppedWorkers,0);assert.equal(cancelledSweeps,0);
  };
  const completed={...state},settingsValue=snapshots.value,workers=state.workers;
  Object.assign(state,{frames:[],evaluations:[],scenario:null,grid:null,selected:0,next:0,valid:false,followLive:true,sweep:null,sweepRuns:[],generation:17});
  for (const mode of ['idle','running']) {
    state.mode=mode;context.controls();
    assert.equal($('firstSnapshot').disabled,false,`First view must be available while ${mode} without records`);
    const frames=state.frames,evaluations=state.evaluations;
    assertViewOnly();
    assert.equal(state.mode,mode,'Restoring the preview must not pause generation');
    assert.equal(state.followLive,true);assert.equal(state.selected,0);assert.equal(state.next,0);
    assert.equal(state.generation,17);assert.equal(state.scenario,null);assert.equal(state.valid,false);
    assert.equal(state.frames,frames);assert.equal(state.evaluations,evaluations);
    assert.equal(state.frames.length,0);assert.equal(state.evaluations.length,0);
    assert.equal(state.workers,workers);assert.equal(stoppedWorkers,0);
    assert.equal(snapshots.value,settingsValue);assert.equal(context.location.hash,'#old');
    assert.equal($('firstSnapshot').disabled,false);
  }
  Object.assign(state,completed);fitCalls=0;
  vm.runInContext('controls();',context);
  assert.equal(Number($('timeSlider').max),3);assert.equal(Number($('timeSlider').value),3);
  for (const mode of ['done','paused','running','cancelled']) {state.mode=mode;state.selected=2;state.followLive=false;context.controls();assertViewOnly();}
  state.mode='done';state.selected=3;context.controls();
  vm.runInContext('toggleReplay();stopReplay();toggleReplay();',context);
  assert.equal(pending.size,1,'Rapid start/stop/start must retain only one rAF');
  assertViewOnly();
  const [id,callback]=pending.entries().next().value;pending.delete(id);callback(300);
  assert.equal(pending.size,1,'Replay tick must retain only one next rAF');assert.equal(state.selected,1);
  vm.runInContext('stopReplay();',context);state.mode='running';state.selected=3;state.followLive=true;
  state.scenario.wire=Array.from({length:5},()=>({}));state.busy=true;
  const predictedCandidates=[{id:'1:h',center:[10,20],status:'pending'}];
  const beforeFit=fitCalls;assertViewOnly();assert.equal(state.selected,3);assert.equal(state.mode,'running');assert.equal(state.followLive,true);
  assert.equal(state.frames.length,3,'View reset must preserve completed records');assert.equal(fitCalls-beforeFit,4);assert.equal(pending.size,0);
  const frame={t:4,Q:4,admitted:4,rejected:0,ms:1,candidates:predictedCandidates,psptMs:2,method:'guarded-tuned'};
  await context.receiveRunMessage({type:'frame',requestId:state.generation,frame,evaluation:{},next:4},state.generation);
  assert.equal(state.frames.length,4,'Worker results arriving after view reset must be retained');
  assert.equal(state.frames.at(-1),frame);assert.equal(state.selected,4,'Live following must continue after a view reset');
  assert.equal(state.mode,'running');assert.equal(state.followLive,true);
  assert.equal(state.busy,true,'Run remains busy until the worker confirms a pause or completion');assert.equal(pending.size,0);
  state.workers=[{stop(){stoppedWorkers++;}}];
  state.generatedSnapshots=3;state.measurementTotal=3;
  $('inspector').textContent='old D/A/Q';$('diagnosticSummary').textContent='old Theorem 2';
  state.sweep=null; state.sweepRuns=[]; context.cancel(true);
  for (const [id,callback] of [...pending]) {pending.delete(id);callback(400);}
  assert.equal(pending.size,0);assert.equal(stoppedWorkers,1);assert.equal(cancelledSweeps,0);
  assert.equal(state.frames.length,0);assert.equal(state.evaluations.length,0);assert.equal(state.scenario,null);assert.equal(state.valid,false);
  assert.equal($('generationProgress').value,0);assert.equal($('runProgress').value,0);
  assert.equal(state.generatedSnapshots,0);assert.equal(state.measurementTotal,0);
  assert.equal(Number($('timeSlider').max),1);assert.equal(Number($('timeSlider').value),0);assert.equal($('timeSlider').disabled,true);
  assert.equal($('snapshotLabel').textContent,'0 / 3');
  assert.equal($('diagnosticSummary').textContent,'No diagnostics yet. Run comparison or complete a parameter sweep.');
  assert.equal($('inspector').textContent,'','Reset clears stale inspection without restoring the removed hint');
  assert.equal(charts.get('diagnosticChart').length,0);assert.equal(charts.get('profileChart').length,0);
  assert.equal(charts.get('countChart')[0].length,0);assert.equal(charts.get('countChart')[1].length,0);
  assert.equal(context.runWorker,null);assert.equal(context.evalWorker,null);assert.equal(context.hoverWorker,null);
});

function runUiContext(total=120) {
  const nodes=new Map(),posted=[],drawn=[],errors=[];
  const $=id=>{if (!nodes.has(id)) nodes.set(id,{id,dataset:{},value:'',options:[],
    replaceChildren(...options){this.options=options;this.value=options[0]?.value ?? '';},
    focus(){context.document.activeElement=this;},removeAttribute(name){delete this.dataset[name];}});return nodes.get(id);};
  const snapshotInput={value:String(total)},elements=[];elements.namedItem=()=>snapshotInput;$('sweepSettings').elements=[];
  const state={generation:1,busy:true,mode:'running',scenario:{input:{snapshots:total}},
    next:0,frames:[],frameTimes:[],evaluations:[],selected:0,followLive:true,sweepRuns:[],valid:true};
  const context=vm.createContext({state,$,performance,form:{elements},document:{body:{dataset:{}},createElement:()=>({})},DEFAULT_INPUT,
    runWorker:{postMessage:message=>posted.push({...message})},
    diagnosticWorker:null,diagnosticView:{reset(){}},paintComputeClock(){},
    renderSelected:()=>drawn.push(state.selected),notice:text=>{$('status').textContent=text;},
    hashField:async()=> 'completed-hash',requestAnimationFrame:()=>assert.fail('UI receipt must not depend on a repaint'),
    fail:error=>errors.push(error),makeWorker:()=>assert.fail('Only prepared messages create inspection workers'),
  });
  attachProtocolView(context);
  vm.runInContext(section('function controls()','function cancel(')+section('async function receiveRunMessage(','async function hashField('),context);
  return {context,state,$,posted,drawn,errors};
}

test('export controls enable sweep-only downloads and preserve the chosen source when both result types exist',async()=>{
  const {context,state,$}=runUiContext(3),downloaded=[],runs=[{input:{seed:7,snapshots:3}}];
  Object.assign(state,{mode:'idle',valid:false,frames:[],sweepRuns:[]});context.controls();
  assert.equal($('exportSourceSelect').disabled,true);
  for(const id of ['exportJson','exportCsv','exportPng']) assert.equal($(id).disabled,true);
  state.sweepRuns=runs;context.controls();
  assert.equal($('exportSourceSelect').disabled,false);assert.equal($('exportSourceSelect').value,'sweep');
  for(const id of ['exportJson','exportCsv','exportPng']) assert.equal($(id).disabled,false);
  assert.match($('exportCsvDescription').textContent,/per seed and method/);
  assert.match($('exportPngDescription').textContent,/Both sweep recall charts/);
  Object.assign(context,{Blob,download:(blob,name)=>downloaded.push({blob,name}),
    sweepCsv:actual=>{assert.equal(actual,runs);return 'seed,method\r\n7,guarded\r\n';},
    psptSnapshotCsv:()=>assert.fail('A sweep export must not use comparison snapshots')});
  vm.runInContext(section("$('exportCsv').onclick", "$('exportPng').onclick"),context);
  $('exportCsv').onclick();
  assert.equal(downloaded[0].name,'echomap-parameter-sweep.csv');
  assert.match(await downloaded[0].blob.text(),/7,guarded/);
  state.valid=true;state.frames=[{t:1},{t:2},{t:3}];context.controls();
  assert.equal($('exportSourceSelect').value,'sweep','New comparison results must not silently change the chosen export');
  $('exportSourceSelect').value='comparison';context.controls();context.controls();
  assert.equal($('exportSourceSelect').value,'comparison');
  assert.deepEqual($('exportSourceSelect').options.map(option=>option.value),['comparison','sweep']);
  assert.match($('exportCsvDescription').textContent,/per snapshot and method/);
  assert.match($('exportPngDescription').textContent,/current snapshot/);
  state.frames=[];context.controls();assert.equal($('exportSourceSelect').value,'sweep');
  state.sweepRuns=[];context.controls();
  for(const id of ['exportJson','exportCsv','exportPng']) assert.equal($(id).disabled,true);
});

test('completed runs offer reset-and-run plus replay, while active and partial runs keep their own controls',()=>{
  const {context,state,$}=runUiContext(3);
  const actionIds=['runButton','pauseButton','stepButton','cancelButton','completedReplayButton'];
  const visible=()=>actionIds.filter(id=>!$(id).hidden);
  for (const mode of ['idle','cancelled']) {
    state.mode=mode;state.frames=mode==='idle'?[]:[{t:1}];context.controls();
    assert.deepEqual(visible(),['runButton']);assert.equal($('runButton').textContent,'Run comparison');
    assert.equal($('completedReplayButton').disabled,true);
  }
  for (const mode of ['running','paused']) {
    state.mode=mode;context.controls();
    assert.deepEqual(visible(),['pauseButton','stepButton','cancelButton']);
    assert.equal($('pauseButton').textContent,mode==='paused'?'Resume':'Pause');
  }
  context.document.activeElement=$('pauseButton');
  state.mode='done';state.frames=[{t:1},{t:2},{t:3}];state.busy=false;context.controls();
  assert.deepEqual(visible(),['runButton','completedReplayButton']);
  assert.equal($('runActions').dataset.mode,'complete');
  assert.equal($('runButton').textContent,'Reset & run');assert.equal($('completedReplayButton').textContent,'Replay');
  assert.equal($('runButton').disabled,false);assert.equal($('completedReplayButton').disabled,false);
  assert.equal(context.document.activeElement,$('runButton'),'Move keyboard focus out of a newly hidden action');
  state.connecting=true;context.controls();
  assert.equal($('runButton').disabled,true);assert.equal($('completedReplayButton').disabled,true);
  state.connecting=false;state.valid=false;context.controls();
  assert.deepEqual(visible(),['runButton'],'Failed result validation must not expose completed-run actions');
  state.valid=true;state.frames=[];context.controls();assert.deepEqual(visible(),['runButton']);
});

test('replay follows the live snapshot timestamps at each speed without accumulating redraw delay',async()=>{
  const {context,state,$,posted,drawn,errors}=runUiContext(4),pending=new Map();let frameId=0,now=0;
  context.performance={now:()=>now};
  context.requestAnimationFrame=callback=>{const id=++frameId;pending.set(id,callback);return id;};
  context.cancelAnimationFrame=id=>pending.delete(id);context.replayFrame=0;
  context.createWorker=()=>assert.fail('Replay must not create a worker');
  context.prepare=()=>assert.fail('Replay must not restart calculation');
  $('playbackSpeed').value='1';
  vm.runInContext(section('function stopReplay()','function controls()')+section('function replayTick(','function resetView(')
    +section("$('replayButton').onclick", "document.addEventListener('visibilitychange'"),context);
  const frames=state.frames,evaluations=state.evaluations,scenario=state.scenario;
  for (const [i,arrival] of [300,340,420,450].entries()) {
    now=arrival;
    await context.receiveRunMessage({type:'frame',requestId:1,next:i+1,frame:{t:i+1},evaluation:{}},1);
  }
  await context.receiveRunMessage({type:'status',requestId:1,mode:'done'},1);
  assert.deepEqual(errors,[]);assert.deepEqual(state.frameTimes,[0,40,120,150]);
  now=1000;
  $('completedReplayButton').onclick();
  assert.equal(state.selected,1);assert.equal(Number($('timeSlider').value),1);assert.equal(drawn.at(-1),1);
  assert.equal(state.replay,true);assert.equal(state.followLive,false);assert.equal(pending.size,1);
  assert.equal($('replayButton').textContent,'Stop');assert.equal($('completedReplayButton').textContent,'Stop');
  const tick=time=>{now=time;const [id,callback]=pending.entries().next().value;pending.delete(id);callback(time);};
  tick(1016);tick(1039);assert.equal(state.selected,1);
  tick(1041);assert.equal(state.selected,2);tick(1119);assert.equal(state.selected,2);
  tick(1120);assert.equal(state.selected,3);tick(1150);assert.equal(state.selected,4);
  tick(2149);assert.equal(state.selected,4);
  tick(2150);assert.equal(state.selected,1,'Restart at the first snapshot after one second');
  tick(2190);assert.equal(state.selected,2,'The next lap keeps the recorded run cadence');
  $('completedReplayButton').onclick();
  assert.equal(state.replay,false);assert.equal(pending.size,0);
  assert.equal($('replayButton').textContent,'Replay');assert.equal($('completedReplayButton').textContent,'Replay');
  for(const speed of [2,4]){
    const start=now+100;
    $('playbackSpeed').value=String(speed);now=start;state.selected=2;
    $('replayButton').onclick();assert.equal($('completedReplayButton').textContent,'Stop');
    tick(start+79/speed);assert.equal(state.selected,2);
    const arrival=start+1500;
    tick(arrival);assert.equal(drawn.at(-1),4,'A delayed repaint still displays the final snapshot');
    tick(arrival+999);assert.equal(state.selected,4,'Speed does not shorten the one-second hold');
    tick(arrival+1000);assert.equal(state.selected,1);
    tick(arrival+1000+150/speed);assert.equal(state.selected,4);
    $('replayButton').onclick();assert.equal(pending.size,0,'Stop during the hold cancels the next lap');
    assert.equal($('completedReplayButton').textContent,'Replay');
  }
  assert.equal(state.frames,frames);assert.equal(state.evaluations,evaluations);assert.equal(state.scenario,scenario);assert.equal(state.next,4);
  assert.deepEqual(posted,[],'Playback sends no run or worker commands');
  for (const patch of [{mode:'running'},{mode:'paused'},{mode:'cancelled'},{mode:'done',valid:false},{mode:'done',connecting:true},{mode:'done',frames:[]}]) {
    Object.assign(state,{mode:'done',valid:true,connecting:false,frames,selected:2},patch);
    $('completedReplayButton').onclick();assert.equal(state.replay,false);assert.equal(state.selected,2);assert.equal(pending.size,0);
  }
});

test('reset-and-run clears the completed result and replay but preserves current parameters and seed',async()=>{
  const {context,state,$,errors}=runUiContext(3),commands=[],input={...DEFAULT_INPUT,snapshots:3,vehicles:4,seed:923};
  let stopped=0,cancelledReplay=0;
  Object.assign(state,{mode:'done',frames:[{t:1},{t:2},{t:3}],evaluations:[{},{},{}],frameTimes:[0,40,120],selected:3,next:3,
    workers:[{stop(){stopped++;}}],replay:true,generatedSnapshots:3,measurementTotal:3});
  Object.assign(context,{hoverGeneration:0,hoverTimer:0,hoverWorker:{},evalWorker:{},replayFrame:19,location:{hash:'#old'},
    settings:()=>({...input}),fillSettings:()=>assert.fail('Restart must not restore default parameters'),clearTimeout(){},
    currentHeatmapBounds:()=>[-14,128,-33,41],
    cancelAnimationFrame:id=>{if(id===19)cancelledReplay++;},
    createWorker:name=>{assert.equal(name,'run');return {postMessage:message=>commands.push(message),terminate(){}};},
    map:{fit(){}},baselineMap:{fit(){}},densityMap:{fit(){}},contrastMap:{fit(){}},
  });
  vm.runInContext(section('function stopReplay()','function controls()')+section('function cancel(','function fail(')
    +section("$('runButton').onclick", "$('pauseButton').onclick"),context);
  context.controls();assert.equal($('runButton').textContent,'Reset & run');
  await $('runButton').onclick();
  assert.equal(stopped,1);assert.equal(cancelledReplay,1);assert.equal(state.replay,false);
  assert.equal(state.frames.length,0);assert.equal(state.evaluations.length,0);assert.equal(state.selected,0);assert.equal(state.next,0);
  assert.equal(state.frameTimes.length,0);
  assert.equal(state.mode,'running');assert.equal(state.busy,true);assert.equal(state.generatedSnapshots,0);
  assert.equal(commands.length,1);assert.equal(commands[0].type,'start');assert.deepEqual({...commands[0].input},input);
  assert.deepEqual(JSON.parse(decodeURIComponent(context.location.hash.slice(3))),input);
  assert.equal($('runButton').hidden,true);assert.equal($('completedReplayButton').hidden,true);assert.deepEqual(errors,[]);
});

test('run shortcuts use the existing buttons from focused controls and respect disabled, modal and IME states',async()=>{
  const {JSDOM}=await import('jsdom');
  const {window}=new JSDOM(readFileSync(new URL('../../drf.html',import.meta.url),'utf8'),{runScripts:'outside-only'});
  try {
    const document=window.document,$=id=>document.getElementById(id),calls=[];
    Object.assign(window,{$,state:{mode:'idle',frames:[]}});
    for(const id of ['runButton','newMapRun']) {$(id).disabled=false;$(id).onclick=()=>calls.push(id);}
    window.eval(section("document.addEventListener('keydown'","for (const id of ['showInterpolation'"));
    const key=(target,options={})=>{
      const event=new window.KeyboardEvent('keydown',{key:'Enter',bubbles:true,cancelable:true,...options});
      target.dispatchEvent(event);return event;
    };
    for(const modifier of ['metaKey','ctrlKey']) for(const shiftKey of [false,true]) {
      for(const target of [document.body,document.querySelector('input'),$('computeDevice'),$('runButton')]) {
        const before=calls.length,event=key(target,{[modifier]:true,shiftKey});
        assert.equal(calls.length,before+1);assert.equal(calls.at(-1),shiftKey?'newMapRun':'runButton');
        assert.equal(event.defaultPrevented,true);
      }
    }
    calls.length=0;
    for(const options of [{},{ctrlKey:true,altKey:true},{metaKey:true,repeat:true},{ctrlKey:true,isComposing:true}]) key(document.body,options);
    const prevented=new window.KeyboardEvent('keydown',{key:'Enter',ctrlKey:true,bubbles:true,cancelable:true});
    prevented.preventDefault();document.body.dispatchEvent(prevented);
    for(const id of ['aboutDialog','shareDialog','analysisDialog']) {
      $(id).open=true;
      key(document.body,{metaKey:true});key(document.body,{ctrlKey:true,shiftKey:true});
      $(id).open=false;
    }
    $('runButton').disabled=true;$('newMapRun').disabled=true;
    key(document.body,{ctrlKey:true});key(document.body,{metaKey:true,shiftKey:true});
    assert.deepEqual(calls,[]);
    window.state.frames=[{t:1},{t:2}];window.state.selected=1;
    assert.equal(key($('inspector'),{key:'ArrowRight'}).defaultPrevented,false);
    assert.equal(window.state.selected,1,'Keyboard scrolling a long readout preserves its snapshot');
  } finally {window.close();}
});

test('timeline and replay stay locked until the run ends, including paused and preparing states',async()=>{
  const {context,state,$,posted,errors}=runUiContext(5),events=new Map(),pending=new Map();let frameId=0;
  context.document.addEventListener=(name,callback)=>events.set(name,callback);
  context.requestAnimationFrame=callback=>{const id=++frameId;pending.set(id,callback);return id;};
  context.cancelAnimationFrame=id=>pending.delete(id);
  context.replayFrame=0;context.hoverGeneration=0;context.renderSweep=()=>{};
  context.performance={now:()=>1000};
  $('playbackSpeed').value='1';
  vm.runInContext(section('function stopReplay()','function controls()')
    +section('function replayTick(','function resetView(')
    +section("$('timeSlider').oninput", "for (const id of ['showInterpolation'"),context);
  const key=key=>events.get('keydown')({key,code:key===' ' ? 'Space' : key,target:{matches:()=>false},preventDefault(){}});
  for (const [mode,prepared] of [['running',false],['running',true],['paused',true]]) {
    state.mode=mode;state.scenario=prepared ? {input:{snapshots:5}} : null;
    state.frames=prepared ? [{t:1},{t:2},{t:3}] : [];state.evaluations=state.frames.map(()=>({}));
    state.frameTimes=prepared ? [0,40,120] : [];state.lastFrameAt=990;
    state.next=state.frames.length;state.selected=state.frames.length;state.followLive=true;state.replay=false;
    context.controls();
    assert.equal($('timeSlider').disabled,true);assert.equal($('replayButton').disabled,true);
    const selected=state.selected;
    $('timeSlider').value=1;$('timeSlider').oninput();
    assert.equal(Number($('timeSlider').value),selected,'Synthetic input also restores the current live position');
    key('ArrowLeft');key('ArrowRight');key(' ');$('replayButton').onclick();
    assert.equal(state.selected,selected);assert.equal(state.followLive,true);assert.equal(state.replay,false);
    assert.equal(context.hoverGeneration,0);assert.equal(pending.size,0);
    state.replay=true;context.replayTick(1000);
    assert.equal(state.replay,false,'A stale replay callback cannot advance an active run');
    assert.equal(state.selected,selected);assert.equal(state.followLive,true);assert.equal(pending.size,0);
  }
  state.mode='running';
  await context.receiveRunMessage({type:'frame',requestId:1,frame:{t:4},evaluation:{},next:4},1);
  assert.equal(state.selected,4,'The next received snapshot remains selected after blocked navigation');
  assert.equal(state.followLive,true);assert.deepEqual(posted,[]);assert.deepEqual(errors,[]);
  for (const mode of ['done','cancelled']) {
    state.mode=mode;state.selected=4;state.followLive=true;context.controls();
    assert.equal($('timeSlider').disabled,false);assert.equal($('replayButton').disabled,false);
    $('timeSlider').value=2;$('timeSlider').oninput();
    assert.equal(state.selected,2);assert.equal(state.followLive,false);
    key('ArrowLeft');assert.equal(state.selected,1);key('ArrowRight');assert.equal(state.selected,2);
    $('replayButton').onclick();assert.equal(state.replay,true);assert.equal(pending.size,1);
    const [id,callback]=pending.entries().next().value;pending.delete(id);callback(1080);
    assert.equal(state.selected,3);context.stopReplay();assert.equal(pending.size,0);
  }
  state.frames=[];state.mode='cancelled';context.controls();
  assert.equal($('timeSlider').disabled,true);assert.equal($('replayButton').disabled,true);
});

test('fields follow EchoSpline through replay and saved previous-CNN results retain their distinct label',async t=>{
  const {JSDOM}=await import('jsdom');
  const dom=new JSDOM(readFileSync(new URL('../../drf.html',import.meta.url),'utf8'),{pretendToBeVisual:true});
  try {
    const document=dom.window.document, $=id=>document.getElementById(id);
    const sceneGrid={domain:[0,100,-20,30]},wideGrid={domain:[-35,132,-40,50]};
    const snapshots=[1,2,3].map(t=>({t})), joined={t:1}, early={t:2,grid:wideGrid};
    const sample=(t,at,field)=>({t,at,field,result:{ms:1},evaluation:{}});
    const state={method:'compare',mode:'running',followLive:true,selected:1,grid:sceneGrid,frames:[joined],evaluations:[],
      scenario:{input:{snapshots:3,vehicles:3},domain:LAYERED_DOMAIN,cameraBounds:LAYERED_DOMAIN,walls:[[[0,8],[80,12]]],wire:snapshots,truth:snapshots},
      methodFrames:{echoSpline:[sample(1,5),sample(2,10,early)],guarded:[sample(1,15)]}};
    const maps={};
    for(const name of ['map','baselineMap','densityMap','contrastMap'])maps[name]={set(value){this.state=value;}};
    const context=vm.createContext({$,document,form:$('settings'),state,rightMethods,slamVariantName,recordedMethodName,isDirectPredictRecord,activeRightMethods,isSplineSlam,slamMapFrame,slamMapBounds,setMethodLabel,apLayouts,apPlans,apLabel,usesAP,
      ...maps,hoverGeneration:0,PAPER_DOMAIN,wallXRange,interpolationResult,fmt:String,performance,
      percentile,renderInterpolationPanel(){},drawComparisonHistory(){},renderDiagnostics(){}});
    vm.runInContext(section('function sceneViewKey(','// Sweep diagnostics'),context);
    await t.test('Direct AP names stay fixed from preview through disabled controls and recorded results',()=>{
      const id='spline-slam-range',left=$('leftMethod'),right=$('rightMethod'),ap=$('settings').elements.apMode;
      const input=normalizeInput({...PAPER_SETTINGS,scene:'layered',route:'free',vehicles:10,speedProfile:'variable',seed:1400001,
        leftMethod:id,leftSlamVariant:'geometry',rightMethod:id,slamVariant:'motion',apMode:'single'});
      const protocol=echoProtocol(input),option=$('directRangeMethod').cloneNode(true);
      option.id='left-directRangeMethod';left.add(option);left.value=id;right.value=id+':motion';
      const plan=new dom.window.Option(apLabel(input.apMode),input.apMode);
      ap.add(plan);ap.value=input.apMode;ap.disabled=false;
      context.sceneFormInput=()=>input;context.createSceneGeometry=()=>state.scenario;
      const preview=context.state={...state,scenario:null,methodFrames:null,frames:[],selected:0};
      for(const phase of ['preview','preparing','running']){
        ap.disabled=phase!=='preview';
        if(phase==='preparing')preview.pendingInput=input;
        if(phase==='running')Object.assign(preview,{...state,scenario:{...state.scenario,input},protocol});
        context.renderSelected();
        assert.equal($('methodGuarded').title,protocol.echoSpline.name,phase);
        assert.equal($('methodBaseline').title,protocol.guarded.name,phase);
        assert.equal(option.text,protocol.echoSpline.name,phase);
        assert.equal(left.title,'SLAM (Geometry only · 2 APs)');
        assert.deepEqual(maps.map.state.fixedAPs,protocol.echoSpline.parameters.fixedAPs,phase);
        assert.equal(maps.baselineMap.state.fixedAPs,undefined,phase);
        assert.equal($('slamAPLegend').hidden,false,phase);
        assert.match($('mapCanvas').getAttribute('aria-label'),/AP1 at \(-15, 10\).*AP2 at \(-15, -30\)/);
        assert.deepEqual(maps.map.state.cameraBounds,maps.baselineMap.state.cameraBounds,phase);
        assert.ok(maps.map.state.xRange[0]<-15 && maps.map.state.cameraBounds[2]<-30);
        assert.doesNotMatch(right.title,/APs/);
      }
      context.state=state;option.remove();plan.remove();right.value='wmp';
    });
    for(const route of ['free','random','straight',undefined]){
      state.scenario.input.route=route;
      context.renderSelected();
      assert.equal($('echoOnlyMethod'),null);
      assert.equal($('directRangeMethod').textContent,'SLAM (Geometry only · 2 APs)');
    }
    delete state.scenario.input.route;
    const fleetBounds=[0,80,2,19];
    state.scenario.fleetCameraBounds=[null,null,fleetBounds];
    context.renderSelected();
    assert.deepEqual(maps.map.state.cameraBounds,fleetBounds,'a larger cached scene uses the selected fleet prefix');
    for(const view of [maps.map,maps.baselineMap]) assert.equal(view.state.preferredYSpan,75);
    for(const view of [maps.densityMap,maps.contrastMap]){
      assert.deepEqual(view.state.cameraBounds,fleetBounds);
      assert.equal(view.state.preferredYSpan,undefined,'do not inherit the upper maps’ minimum height');
      assert.equal(view.state.aspectMode,'fill');
    }
    delete state.scenario.fleetCameraBounds;
    const recordedKey=maps.map.state.sceneKey;
    state.scenario.input.drivePastEnds=true;
    context.renderSelected();
    for(const map of Object.values(maps)){
      assert.notEqual(map.state.sceneKey,recordedKey,'the new route resets the archived camera');
      assert.deepEqual(Array.from(map.state.xRange),[-18,98]);
      assert.deepEqual(map.state.wallRange,[0,80],'vehicle framing must not extend the wall');
    }
    delete state.scenario.input.drivePastEnds;
    for(const rightMethod of ['wmp','spline-cnn-fast']){
      $('rightMethod').value=rightMethod;context.renderSelected();
      for(const map of [maps.map,maps.baselineMap]){
        assert.deepEqual(map.state.wallRange,[0,80]);
        assert.equal(map.state.fillPanel,false);
      }
      assert.equal($('previousCnnNote').hidden,true);assert.equal($('rightMethod').hidden,false);
    }
    await t.test('left estimator names and two simultaneous SLAM overlays follow their own snapshots',()=>{
      const {protocol,methodFrames}=state,truth=state.scenario.truth;
      state.protocol={echoSpline:{id:'pair-ridge'},guarded:{id:'echoSpline',name:'EchoSpline'}};
      context.renderSelected();
      assert.equal($('slamMetrics').hidden,true);
      assert.equal($('poseHistory').hidden,true);
      assert.equal($('methodGuarded').title,rightMethods['pair-ridge'].name);
      assert.equal($('methodBaseline').title,'EchoSpline');
      assert.equal($('mapCanvas').getAttribute('aria-label'),rightMethods['pair-ridge'].name+' wall estimate');
      assert.equal($('showInterpolation').disabled,true);
      state.method='guarded';context.renderSelected();
      assert.equal($('leftMethod').hidden,true);assert.equal($('rightMethod').hidden,false);
      assert.equal($('rightMethod').parentElement,$('primaryMapName').parentElement);
      state.method='compare';
      state.protocol={echoSpline:{id:'spline-slam',parameters:{poseInputs:'starts-and-echoes'}},
        guarded:{id:'spline-slam-range',parameters:{poseInputs:'anchor-echoes-and-direct-ranges'}}};
      state.scenario.truth=snapshots.map(({t})=>({t,p:[[t,2],[t+5,3]]}));
      const run=(count,error)=>Array.from({length:count},(_,k)=>({...sample(k+1,10*(k+1)),
        result:{ms:1,anchorWorld:[1,2],estimatedPoses:[[k+1,2],[k+6+error,3]]},evaluation:{poseRmseM:error}}));
      state.methodFrames={echoSpline:run(2,2),guarded:run(1,3)};
      $('slamVehicleDetails').open=true;
      context.renderSelected();
      assert.equal($('leftMethod').hidden,true,'archived results show their recorded title, not a live receiver');
      assert.match($('primaryMapName').textContent,/No Direct/);
      assert.equal($('rightMethod').parentElement,$('secondaryMapName').parentElement);
      assert.equal($('slamPoseSideField').hidden,false);
      assert.equal($('slamMetrics').hidden,false);
      assert.equal($('poseHistory').hidden,false);
      assert.deepEqual([$('poseSnapshot').textContent,$('bPoseSnapshot').textContent],['2','1']);
      assert.equal(maps.map.state.slamOverlay.t,2);assert.equal(maps.baselineMap.state.slamOverlay.t,1);
      assert.deepEqual(maps.map.state.slamBounds,maps.baselineMap.state.slamBounds);
      for(const [key,t,error] of [['echoSpline',2,2],['guarded',1,3]]){
        $('slamPoseSide').value=key;context.renderSelected();
        assert.deepEqual([$('poseRmseValue').textContent,$('bPoseRmseValue').textContent],['2.00','3.00']);
        assert.equal($('trajectoryRmseValue').textContent,'—','V1-excluded archives have no all-vehicle trajectory score');
        assert.match($('slamPoseLabel').textContent,new RegExp('Snapshot '+t+' .*RMSE .*'+error+'.00 m'));
        assert.equal($('slamPoseRows').rows[1].cells[3].textContent,error.toFixed(2));
      }
      // Left errors are (0,0) and (0,2), right errors are (0,3).
      for(const list of Object.values(state.methodFrames))for(const f of list)f.result.posePopulation='all';
      state.methodFrames.echoSpline[0].result.estimatedPoses[1]=[6,3];
      state.methodFrames.echoSpline[0].evaluation.poseRmseM=0;
      state.methodFrames.echoSpline[1].evaluation.poseRmseM=Math.SQRT2;
      state.methodFrames.guarded[0].evaluation.poseRmseM=3/Math.SQRT2;
      $('slamVehicleDetails').open=false;$('slamPoseSide').value='echoSpline';
      context.renderSelected();
      assert.deepEqual([$('poseRmseValue').textContent,$('bPoseRmseValue').textContent],['1.41','2.12']);
      assert.deepEqual([$('trajectoryRmseValue').textContent,$('bTrajectoryRmseValue').textContent],['1.00','2.12']);
      state.scenario.truth=truth;state.protocol=protocol;state.methodFrames=methodFrames;
    });
    await t.test('SLAM pose key, per-vehicle rows and camera follow the SLAM snapshot in both views',()=>{
      const originalTruth=state.scenario.truth,originalRight=state.methodFrames.guarded;
      state.scenario.truth=snapshots.map(({t})=>({t,p:[[t,2],[t+5,3]]}));
      state.methodFrames.guarded=[1,2].map(t=>({...sample(t,t*12),result:{ms:1,anchorWorld:[1,2],estimatedPoses:[[t,2],[t+8,7]]},evaluation:{poseRmseM:5}}));
      $('slamVehicleDetails').open=true;
      for(const [rightMethod,variant] of [['spline-slam-range','motion'],['spline-slam-range','geometry'],['drive-slam','drive'],['drive-slam-survey','drive-survey']]){
        $('rightMethod').value=rightMethod+(variant==='motion'?':motion':'');
        for(const method of ['compare','guarded']){
          state.method=method;state.replay=true;
          for(const t of [2,1]){
            state.replayPosition=t*12;
            context.renderSelected();
            assert.equal($('rightMethod').selectedOptions[0].text,slamVariantName(rightMethod,variant,'2 APs'));
            assert.equal($('rightMethod').hidden,false);
            assert.equal($('echoOnlyMethod'),null);
            assert.equal($('directRangeMethod').text,slamVariantName('spline-slam-range','geometry','2 APs'));
            const shown=(method==='compare'?maps.baselineMap:maps.map).state;
            assert.equal(shown.fillPanel,true);
            if(method==='compare')assert.equal(maps.map.state.fillPanel,true,'EchoSpline and SLAM use matching comparison axes');
            for(const heatmap of [maps.densityMap,maps.contrastMap])assert.ok(!heatmap.state.fillPanel);
            assert.equal(shown.slamOverlay.t,t);
            assert.equal($('poseRmseValue').textContent,'—');
            assert.equal($('poseLeftKey').hidden,true);
            assert.equal($('poseRightKey').hidden,false);
            assert.equal($('bPoseRmseValue').textContent,'5.00');
            assert.equal($('bPoseSnapshot').textContent,String(t));
            assert.deepEqual(shown.slamOverlay.estimated,[[t,2],[t+8,7]]);
            assert.deepEqual(shown.slamOverlay.reference,[[t,2],[t+5,3]]);
            assert.equal($('slamVehicleDetails').hidden,false);
            if(variant.startsWith('drive')){
              assert.match($('slamSensorNote').textContent,/signed speed and yaw rate.*No APs/);
              assert.match($('slamSensorNote').textContent,variant==='drive-survey'?/0\.3\s+m standard deviation/:/Only V1/);
              assert.equal($('slamAPLegend').hidden,true);
            }
            assert.doesNotMatch($('slamTableCaption').textContent,/V1 start/);
            assert.equal($('slamAnchorLegend'),null);
            assert.equal($('slamStartColumn').hidden,true);
            assert.match($('slamPoseLabel').textContent,new RegExp('Snapshot '+t+' .*RMSE .*5.00 m'));
            assert.equal($('slamPoseRows').rows[1].cells[0].textContent,'V2');
            assert.equal($('slamPoseRows').rows[1].cells[3].textContent,'5.00');
            if(method==='compare')assert.deepEqual(maps.map.state.slamBounds,shown.slamBounds);
          }
        }
      }
      $('rightMethod').value='spline-slam-range';
      state.scenario.input.apMode='uniform24';
      const oldWire=state.scenario.wire;
      state.scenario.wire=[{t:1,slamAP:{ranges:[[0,-1,10,12],[1,-1,15,12],[0,-2,20,12],[1,-2,21,12]]}}];
      state.replayPosition=12;
      context.renderSelected();
      assert.match($('slamSensorNote').textContent,/V1’s start, inter-vehicle distances.*Snapshot 1 .*V1\s\(24\), V2\s\(24\)/);
      assert.equal($('slamAPLegend').hidden,false);
      assert.deepEqual(maps.map.state.fixedAPs,apLayouts.entry2);
      state.scenario.input.apMode='timed24';
      state.scenario.wire.push({t:2,slamAP:state.scenario.wire[0].slamAP});
      state.replayPosition=24;
      for(const method of ['spline-slam-range']){
        $('rightMethod').value=method;
        context.renderSelected();
        assert.match($('slamSensorNote').textContent,/Snapshot 2 .*Timed readings.*0.40.*0.10.*V1\s\(24\), V2\s\(24\)/);
      }
      state.scenario.input.apMode='shadow24';
      state.scenario.wire[1].slamAP={ranges:[[0,-1,30,12],[2,-1,40,12],[2,-2,45,12]]};
      context.renderSelected();
      assert.match($('slamSensorNote').textContent,/Snapshot 2 .*AP readings received .*V1\s\(12\/24\), V2\s\(0\/24\), V3\s\(24\/24\)/);
      state.scenario.wire[1].slamAP.ranges=[];
      context.renderSelected();
      assert.match($('slamSensorNote').textContent,/V1\s\(0\/24\), V2\s\(0\/24\), V3\s\(0\/24\)/);
      state.replayPosition=12;
      context.renderSelected();
      assert.match($('slamSensorNote').textContent,/Snapshot 1 .*AP readings received .*V1\s\(24\/24\), V2\s\(24\/24\), V3\s\(0\/24\)/);
      delete state.scenario.input.apMode;
      state.scenario.wire=oldWire;
      const savedProtocol=state.protocol;
      state.protocol={echoSpline:{},guarded:{id:'spline-slam',parameters:{knownStartVehicles:'all',poseInputs:'starts-and-echoes'}}};
      for(const f of state.methodFrames.guarded){
        f.result.knownStartsWorld=[[1,2],[6,3]];
        f.evaluation.poseRmseM=Math.sqrt(25/2);
      }
      context.renderSelected();
      assert.equal($('slamAPLegend').hidden,true);
      assert.match($('slamPoseLabel').textContent,/RMSE \(V1–V2\) 3.54 m/);
      assert.equal($('slamStartColumn').hidden,false);
      assert.equal($('slamPoseRows').rows[1].cells[4].textContent,'(6.00, 3.00)');
      state.protocol.guarded.parameters.apMode='fixed2';
      context.renderSelected();
      assert.match($('slamSensorNote').textContent,/fixed APs at \(0, −40\), \(100, −40\) m/);
      // An older saved 'single' run must retain its own survey after relocation.
      Object.assign(state.protocol.guarded.parameters,{apMode:'single',fixedAPs:apLayouts.entry2});
      context.renderSelected();
      assert.deepEqual(maps.map.state.fixedAPs,apLayouts.entry2);
      delete state.protocol.guarded.parameters.fixedAPs;
      state.protocol.guarded.parameters.apMode='entry2';
      context.renderSelected();
      for(const [x,y] of apLayouts.entry2)
        assert($('slamSensorNote').textContent.includes(`(${x}, ${y})`.replaceAll('-','−')));
      assert.equal($('slamPoseRows').rows[1].cells[0].textContent,'V2');
      state.scenario.wire=[{t:1,slamAP:{ranges:[]}},{t:2,slamAP:{ranges:[
        [2,-1,20,4],[0,-1,15,3],[1,-1,10,2],[0,-2,30,3],[1,-2,35,2],[2,-2,25,4]
      ]}}];
      state.replayPosition=24;
      context.renderSelected();
      assert.match($('slamSensorNote').textContent,/Snapshot 2 .*both APs .*V1\s\(6\), V2\s\(4\), V3\s\(8\)/);
      state.replayPosition=12; // The EchoSpline pane has already reached snapshot 2.
      context.renderSelected();
      assert.match($('slamSensorNote').textContent,/Snapshot 1 .*No AP readings/);
      assert.doesNotMatch($('slamSensorNote').textContent,/V1\s\(6\)/);
      state.scenario.wire=oldWire;
      context.renderSelected();
      assert.doesNotMatch($('slamSensorNote').textContent,/AP readings/);
      delete state.scenario.input.apMode;
      state.protocol={echoSpline:{},guarded:{id:'spline-slam',parameters:{knownStartVehicles:'all'}}};
      context.renderSelected();
      assert.match($('primaryMapName').textContent,/Recorded Odometry/);
      assert.match($('slamSensorNote').textContent,/Recorded run with displacement/);
      assert.equal(maps.map.state.inferredEllipseFoci,false);
      state.protocol.guarded.parameters.poseInputs='starts-and-echoes';
      context.renderSelected();
      assert.match($('primaryMapName').textContent,/No Direct Ranges/);
      assert.match($('slamSensorNote').textContent,/estimated from reflected ranges/);
      assert.equal(maps.map.state.inferredEllipseFoci,true);
      state.protocol.guarded={...state.protocol.guarded,revision:freeSlamRevision,name:'EchoSpline-SLAM (No Direct · no training)'};
      context.renderSelected();
      assert.equal($('primaryMapName').textContent,state.protocol.guarded.name,'historical runs retain the recorded model');
      assert.equal($('directRangeMethod').textContent,slamVariantName('spline-slam-range','geometry','2 APs'));
      for (const [revision,name] of [['direct-bank-c-20261209','Direct Bank C · V1 heading (local)'],
        ['direct-predict-facet-dwell-6','Direct Predict · V1 heading (local)']]) {
        state.protocol.guarded={id:'spline-slam-range',revision,name,parameters:{poseInputs:'anchor-echoes-and-direct-ranges'}};
        context.renderSelected();
        assert.equal($('primaryMapName').textContent,name);
        assert.equal($('rightMethod').hidden,true);
        assert.equal($('directRangeMethod').textContent,slamVariantName('spline-slam-range','geometry','2 APs'));
      }
      state.protocol=savedProtocol;
      state.method='echoSpline';context.renderSelected();assert.equal($('slamVehicleDetails').hidden,true);
      assert.equal(maps.map.state.fillPanel,false,'EchoSpline on its own returns to the original map scale');
      state.method='compare';state.replay=false;state.scenario.truth=originalTruth;state.methodFrames.guarded=originalRight;
      $('slamVehicleDetails').open=false;$('rightMethod').value='wmp';
    });
    const savedInput=Object.freeze({snapshots:3,rightMethod:'spline-cnn'}),savedProtocol=echoProtocol(savedInput);
    savedProtocol.guarded.name='EchoSpline-CNN';
    Object.freeze(savedProtocol.guarded);Object.freeze(savedProtocol);
    const saved=JSON.stringify({savedInput,savedProtocol}),frames=state.frames;
    state.scenario.input=savedInput;state.protocol=savedProtocol;
    for(const method of ['compare','guarded']){
      state.method=method;context.renderSelected();
      const title=$(method==='guarded'?'primaryMapName':'secondaryMapName');
      assert.equal(title.textContent,'이전 EchoSpline-CNN');assert.equal(title.hidden,false);
      assert.equal($('rightMethod').hidden,true);assert.equal($('previousCnnNote').hidden,false);
      assert.equal($('methodBaseline').title,'이전 EchoSpline-CNN');
    }
    assert.match($('previousCnnNote').textContent,/이전 EchoSpline-CNN의 저장 결과/);
    assert.equal(state.protocol,savedProtocol);assert.equal(state.scenario.input,savedInput);assert.equal(state.frames,frames);
    assert.equal(JSON.stringify({savedInput,savedProtocol}),saved);
    state.protocol=null;state.method='compare';
    $('rightMethod').value='wmp';
    function check(t,field) {
      context.renderSelected();
      assert.equal(maps.map.state.grid,sceneGrid);assert.equal(maps.baselineMap.state.grid,sceneGrid);
      for(const view of [maps.densityMap,maps.contrastMap]){
        assert.equal(view.state.frame,field);assert.equal(view.state.grid,sceneGrid);
        assert.equal(view.state.wire,snapshots[t-1]);assert.equal(view.state.truth,snapshots[t-1]);
        assert.deepEqual(view.state.history,snapshots.slice(0,t));
      }
    }
    check(2,early);
    state.method='guarded';check(2,early);
    state.mode='done';state.replay=true;
    state.replayPosition=0;check(0,undefined);
    state.replayPosition=8;check(1,joined);
    state.replayPosition=12;check(2,early);
    state.replay=false;state.followLive=false;check(1,joined);
    state.mode='running';state.followLive=true;
    delete state.methodFrames.echoSpline[1].field;check(1,joined); // Older server recording.

    await t.test('a chart resize preserves pending and visible hover only for the same displayed frames',async()=>{
      Object.assign(sceneGrid,{nx:2,ny:1,x:[25,75],y:[5]});
      let resize,scheduled,finish;
      Object.assign(context,{ResizeObserver:class{constructor(cb){resize=cb;}observe(){}},renderSweep(){},
        hoverTimer:0,clearTimeout(){},setTimeout:cb=>{scheduled=cb;},
        hoverWorker:{request:()=>new Promise(resolve=>{finish=resolve;})},
        setMathText:(node,parts)=>{node.textContent=parts[0];}});
      const inspect=vm.runInContext(section('const inspect =','const map =')+'inspect',context);
      vm.runInContext(section('const chartResize =','const labelResize='),context);
      const query=()=>{inspect({x:25,y:5,grid:sceneGrid},1);return scheduled();};
      const pending=query(),generation=context.hoverGeneration;
      resize();assert.equal(context.hoverGeneration,generation);
      finish({t:1});await pending;
      const reading=$('inspector').textContent;
      assert.match(reading,/t=1 · \(/);
      resize();assert.equal($('inspector').textContent,reading);
      state.methodFrames.echoSpline[1].field=early;
      resize();assert.equal($('inspector').textContent,'');assert.ok(context.hoverGeneration>generation);
      const stale=query();
      context.renderSelected(new dom.window.Event('change'));
      finish({t:1});await stale;assert.equal($('inspector').textContent,'');
    });

    await t.test('live maps and replay advance per method while the independent field is still pending',async()=>{
      let now=0;
      Object.assign(state,{generation:1,mode:'running',method:'compare',methodFrames:null,followLive:true,
        frames:[],evaluations:[],frameTimes:[],selected:0,next:0,replay:false,computeClock:null});
      Object.assign(context,{performance:{now:()=>now},requestAnimationFrame:()=>1,replayFrame:0,
        syncComputeClock(){},controls(){},notice:text=>{$('status').textContent=text;},fail:error=>assert.fail(error.message),hashField:async()=>''});
      vm.runInContext(section('async function receiveRunMessage(','async function hashField(')+
        section('function replayTick(','function resetView('),context);
      const send=async message=>{await context.receiveRunMessage({requestId:1,...message},1);};
      const method=(side,t,at)=>send({type:'method-frame',side,t,at,result:{ms:1},evaluation:{}});
      const join=(t,fieldAt)=>send({type:'frame',next:t,fieldAt,frame:{t,grid:structuredClone(wideGrid),methods:{echoSpline:{ms:1},guarded:{ms:1}}},
        evaluation:{methods:{echoSpline:{},guarded:{}}}});
      function expectViews(left,right,field){
        for (const [view,t] of [[maps.map,left],[maps.baselineMap,right],[maps.densityMap,field],[maps.contrastMap,field]]) {
          assert.equal(view.state.frame?.t??0,t);assert.equal(view.state.wire,snapshots[t-1]);
          assert.deepEqual(view.state.history,snapshots.slice(0,t));
        }
        assert.match($('primaryProgress').title,new RegExp('Snapshot '+left+'/3'));
        assert.match($('secondaryProgress').title,new RegExp('Snapshot '+right+'/3'));
        assert.equal($('snapshotLabel').textContent,`${field} / 3`);
      }
      function live(left,right,field){
        assert.ok(state.livePaint,'a completed result schedules painting without waiting for the next pair');
        state.livePaint=0;context.renderSelected({framesOnly:true});expectViews(left,right,field);
      }
      await method('echoSpline',1,2);await method('echoSpline',2,4);live(2,0,0);
      assert.equal($('status').textContent,'EchoSpline 2/3 · WM-P 0/3');
      const leftPane=maps.map.state,rightPane=maps.baselineMap.state;
      await send({type:'field-frame',t:1,at:8,field:{t:1,grid:wideGrid}});live(2,0,1);
      assert.equal(maps.map.state,leftPane);assert.equal(maps.baselineMap.state,rightPane);
      const heat=maps.densityMap.state;
      await method('guarded',1,10);await join(1,8);live(2,1,1);
      assert.equal(maps.map.state,leftPane);assert.equal(maps.densityMap.state,heat);
      assert.equal(state.methodFrames.echoSpline[0].field,undefined);
      await send({type:'field-frame',t:1,at:8,field:{t:1,grid:wideGrid}});
      assert.equal(state.methodFrames.echoSpline[0].field,undefined,'joined fields own their raster once');
      await method('guarded',2,12);await method('guarded',3,14);live(2,3,1);
      assert.equal($('status').textContent,'EchoSpline 2/3 · WM-P 3/3');
      state.mode='paused';context.renderSelected();expectViews(2,3,1);
      $('status').textContent='Pausing after the current snapshot.';
      await join(2,20);assert.equal($('status').textContent,'Pausing after the current snapshot.');
      state.mode='running';live(2,3,2);
      await method('echoSpline',3,24);live(3,3,2);
      assert.equal($('status').textContent,'Both maps complete · updating measurement fields 2 / 3');
      await join(3,60);live(3,3,3);
      assert.equal($('status').textContent,'Both maps complete · measurement fields ready');
      assert.deepEqual(state.frameTimes,[10,20,60]);
      await send({type:'status',mode:'done'});
      assert.equal($('status').textContent,'Complete · 3 snapshots');
      $('playbackSpeed').value='1';
      context.toggleReplay();expectViews(0,0,0);
      assert.equal($('replayButton').textContent,'Stop');
      const tick=(time,...counts)=>{now=time;context.replayTick(time);expectViews(...counts);};
      // Replay has all exact prefixes and can display the field at the wall's timestamp.
      tick(4,2,0,2);tick(8,2,0,2);
      tick(10,2,1,2);tick(14,2,3,2);tick(20,2,3,2);
      tick(24,3,3,3);tick(59,3,3,3);tick(60,3,3,3);
      assert.equal(state.selected,3);
    });

    await t.test('EchoSpline paints immediately and the viewport heatmaps catch up to its latest visible prefix',async()=>{
      const input={snapshots:3,rightMethod:'spline-cnn-fast'};
      Object.assign(state,{generation:1,mode:'running',method:'compare',followLive:true,replay:false,
        fieldViewBounds:wideGrid.domain,protocol:echoProtocol(input),scenario:{...state.scenario,input,wire:snapshots,truth:snapshots},
        frames:[],evaluations:[],frameTimes:[],methodFrames:null,next:0,selected:0,
        livePaint:0,computeClock:null,computePaint:0,computeDisplay:null,nextMapPaintAt:undefined});
      let now=0;
      Object.assign(context,{performance:{now:()=>now},requestAnimationFrame:()=>1,controls(){},notice:text=>{$('status').textContent=text;},
        fail:error=>assert.fail(error.message),hashField:async()=>''});
      vm.runInContext(section('async function receiveRunMessage(','async function hashField(')
        +section('function renderSelected(','// Sweep diagnostics')+section('function replayTick(','function resetView('),context);
      const send=message=>context.receiveRunMessage({requestId:1,...message},1);
      const field=t=>({t,grid:structuredClone(wideGrid),Dbar:Float32Array.of(t),betaHat:Float32Array.of(t/3)});
      const method=(side,t,at,early)=>send({type:'method-frame',side,t,at,result:{ms:t},evaluation:{},field:early});
      const join=(t,fieldAt)=>send({type:'frame',next:t,fieldAt,frame:{...field(t),methods:{echoSpline:{ms:t},guarded:{ms:t}}},
        evaluation:{methods:{echoSpline:{},guarded:{}}}});
      function check(left,right,heat) {
        for(const [view,t] of [[maps.map,left],[maps.densityMap,heat],[maps.contrastMap,heat],[maps.baselineMap,right]]){
          assert.equal(view.state.frame?.t??0,t);
          assert.equal(view.state.wire,snapshots[t-1]);
          assert.deepEqual(view.state.history,snapshots.slice(0,t));
        }
        assert.equal(maps.densityMap.state.frame,maps.contrastMap.state.frame);
        assert.equal($('snapshotLabel').textContent,`${heat} / 3`);
        assert.equal(Number($('timeSlider').value),Math.max(1,heat));
        assert.match($('primaryProgress').title,new RegExp('Snapshot '+left+'/3'));
        assert.match($('secondaryProgress').title,new RegExp('Snapshot '+right+'/3'));
      }
      function live(left,right,heat) {state.livePaint=0;context.renderSelected({framesOnly:true});check(left,right,heat);}
      now=1;await method('guarded',1,now);live(0,1,0);
      now=3;await method('echoSpline',1,now);live(1,1,0);
      now=4;await method('echoSpline',2,now);live(2,1,0);
      assert.equal($('status').textContent,'EchoSpline 2/3 · ES-CNN 1/3');
      assert.equal($('updateP95Value').textContent,'2.0','Time statistics already include the two left estimator results');
      const leftPane=maps.map.state;
      now=8;await join(1,now);live(2,1,1);
      now=12;await send({type:'field-frame',t:2,at:now,field:field(2)});live(2,1,2);
      assert.equal(maps.map.state,leftPane,'A delayed field does not redraw or rewind the wall');
      now=13;await send({type:'field-frame',t:1,at:now,field:field(1)});live(2,1,2);
      assert.equal(state.methodFrames.echoSpline[0].fieldAt,8,'A stale field packet does not change recorded time');
      now=15;await method('guarded',2,now);await join(2,12);live(2,2,2);
      // The third field finished at 16, before either estimator requested painting at t=3.
      now=18;await method('echoSpline',3,now,field(3));live(3,2,3);
      assert.equal($('computeTimeValue').textContent,'0.018');
      now=30;await method('guarded',3,now);await join(3,16);live(3,3,3);
      assert.deepEqual(state.frameTimes,[8,15,30]);
      await send({type:'status',mode:'done'});
      assert.match($('snapshotLabel').title,/1 \/ 3 snapshots/);
      $('playbackSpeed').value='1';context.toggleReplay();check(0,0,0);
      const start=now;
      for(const [at,left,right,heat] of [[1,0,1,0],[3,1,1,1],[4,2,1,2],[8,2,1,2],[11,2,1,2],
        [12,2,1,2],[15,2,2,2],[16,2,2,2],[18,3,2,3],[30,3,3,3]]){
        now=start+at;context.replayTick(now);check(left,right,heat);
      }
      assert.equal($('computeTimeValue').textContent,'0.018');assert.equal($('bComputeTimeValue').textContent,'0.030');
      state.fieldViewBounds=undefined;
    });

    await t.test('held CNN positions paint between fits and replay on the same clock',async()=>{
      const arrivals=[40,41,42,43,100,101,102,103,120,121,122];
      const input={snapshots:arrivals.length,rightMethod:'spline-cnn-fast'};
      const wire=arrivals.map((at,i)=>({t:i+1})),fits={1:[],5:[],9:[],11:[]};
      const records=wire.map(({t})=>({result:{ms:t,curves:fits[t]??fits[t-(t-1)%4]},evaluation:{observed:[t]}}));
      Object.assign(state,{generation:1,mode:'running',method:'compare',followLive:true,replay:false,
        protocol:echoProtocol(input),scenario:{...state.scenario,input,wire,truth:wire},frames:[],evaluations:[],frameTimes:[],
        methodFrames:null,selected:0,next:0,livePaint:0,computePaint:0,computeClock:null,computeDisplay:null,nextMapPaintAt:undefined});
      let now=0,callbacks=[],frameId=0;
      Object.assign(context,{performance:{now:()=>now},requestAnimationFrame:callback=>{callbacks.push(callback);return ++frameId;},
        controls(){},notice(){},fail:error=>assert.fail(error.message),hashField:async()=>''});
      vm.runInContext(section('async function receiveRunMessage(','async function hashField(')
        +section('function renderSelected(','// Sweep diagnostics')+section('function replayTick(','function resetView('),context);
      const send=message=>context.receiveRunMessage({requestId:1,...message},1);
      function expectRight(t){
        const view=maps.baselineMap.state;
        assert.equal(view.frame?.t??0,t);
        assert.equal(view.wire,wire[t-1]);
        assert.equal(view.curves,records[t-1]?.result.curves);
        assert.equal(view.observed,records[t-1]?.evaluation.observed);
        assert.equal(maps.map.state.frame,undefined);
        assert.equal(maps.densityMap.state.frame,undefined);
      }
      const timeline=[[40,1],[43,1],[49,1],[50,2],[59,2],[60,3],[70,4],[100,5],[103,5],[115,6],[120,9],[121,9],[122,11],[145,11]];
      let received=0;
      for(const [at,t] of timeline){
        while(received<arrivals.length && arrivals[received]<=at){
          now=arrivals[received];
          await send({type:'method-frame',side:'guarded',t:received+1,at:now,...records[received]});
          received++;
        }
        now=at;
        // The clock can schedule a map paint for the next animation frame without another worker packet.
        for(let i=0;i<2;i++)for(const paint of callbacks.splice(0))paint(now);
        expectRight(t);
      }
      for(const [i,sample] of state.methodFrames.guarded.entries()){
        assert.equal(sample.at,arrivals[i]);
        assert.equal(sample.result,records[i].result);
        assert.equal(sample.evaluation,records[i].evaluation);
        assert.equal(sample.totalMs,(i+1)*(i+2)/2);
      }
      for(const {t} of wire){
        now=200+t;
        const left={result:{ms:1},evaluation:{}},right=records[t-1];
        await send({type:'method-frame',side:'echoSpline',t,at:now,...left});
        await send({type:'frame',next:t,fieldAt:now,frame:{t,methods:{echoSpline:left.result,guarded:right.result}},
          evaluation:{methods:{echoSpline:left.evaluation,guarded:right.evaluation}}});
      }
      await send({type:'status',mode:'done'});
      $('playbackSpeed').value='1';
      const start=now;
      context.toggleReplay();expectRight(0);
      for(const [at,t] of timeline){now=start+at;context.replayTick(now);expectRight(t);}
    });
  } finally {dom.window.close();}
});

test('hover resolves the displayed snapshot grid for live, replay, geometry, and legacy fields',async()=>{
  const sceneGrid={nx:2,ny:1,domain:[0,100,-1,1],x:[25,75],y:[0]};
  const wideGrid={nx:4,ny:1,domain:[-50,150,-1,1],x:[-25,25,75,125],y:[0]};
  const frame={t:1,epsilonA:.01}, early={t:2,epsilonA:.02,grid:wideGrid}, wire=[{t:1},{t:2}];
  const state={grid:sceneGrid,frames:[frame],methodFrames:{echoSpline:[{}, {field:early}]},scenario:{input:{band:4,perimeter:'exact'},wire}};
  const requests=[],inspector={},view={textContent:''};let scheduled;
  const inspect=vm.runInNewContext(section('const inspect =','const map =')+'inspect',{state,hoverGeneration:0,hoverTimer:0,
    $:id=>id==='inspector'?inspector:view,fmt:String,setMathText:(node,parts)=>{node.textContent=parts[0];},
    hoverWorker:{request:async(msg)=>{requests.push(msg);return {t:msg.snapshots.length};}},
    clearTimeout:()=>{scheduled=null;},setTimeout:fn=>{scheduled=fn;}});
  for (const grid of [wideGrid,sceneGrid]) {
    inspect({x:123,y:0,grid},2);await scheduled();
    const q=requests.at(-1);
    assert.equal(q.grid,wideGrid);assert.equal(q.index,3);assert.equal(q.epsilonA,.02);
    assert.deepEqual(q.snapshots,wire);assert.match(inspector.textContent,/t=2 · \(125, 0\)/);
  }
  inspect({x:123,y:0,grid:sceneGrid},1);
  assert.equal(scheduled,null);assert.equal(inspector.textContent,'');
  inspect({x:73,y:0,grid:sceneGrid},1);await scheduled();
  assert.equal(requests.at(-1).index,1);assert.equal(requests.at(-1).grid,sceneGrid);
  assert.equal(requests.at(-1).snapshots.length,1);assert.match(inspector.textContent,/t=1 · \(75, 0\)/);
  const pannedGrid={nx:2,ny:1,domain:[150,170,-1,1],x:[155,165],y:[0]};
  const panned={t:1,grid:pannedGrid,epsilonA:.03};
  inspect({x:163,y:0,grid:sceneGrid,field:panned},1);await scheduled();
  const pannedQuery=requests.at(-1);
  assert.equal(pannedQuery.grid,pannedGrid);assert.equal(pannedQuery.index,1);
  assert.equal(pannedQuery.epsilonA,panned.epsilonA);assert.deepEqual(pannedQuery.snapshots,wire.slice(0,1));
  assert.match(inspector.textContent,/t=1 · \(165, 0\)/);
});

test('graph timers and table use elapsed time, stop each completed method and remain fixed during replay',async()=>{
  const {context,state,$,errors}=runUiContext(2);let now=1000;
  context.document.hidden=true;context.percentile=percentile;context.performance={now:()=>now};
  vm.runInContext(section('function computeElapsedMs','// Sweep diagnostics'),context);
  const values=()=>['computeTimeValue','bComputeTimeValue','updateP95Value','bUpdateP95Value'].map(id=>$(id).textContent);
  const show=(selected='echoSpline')=>{
    context.renderComputeTimes('echoSpline','guarded',selected,true);
    assert.equal($('primaryTimer').textContent,`${$(selected==='guarded'?'bComputeTimeValue':'computeTimeValue').textContent} s`);
    assert.equal($('secondaryTimer').textContent,`${$('bComputeTimeValue').textContent} s`);
  };
  const clock=(elapsedMs,running,requestId=1)=>context.receiveRunMessage({type:'compute-clock',requestId,elapsedMs,running},requestId);
  const frame=(side,t,at,ms)=>context.receiveRunMessage({type:'method-frame',requestId:1,side,t,at,result:{ms}},1);
  state.methodFrames={echoSpline:[],guarded:[]};
  show();assert.deepEqual(values(),['0.000','0.000','—','—'],'Measurement preparation is outside the computation clock');
  await clock(0,true);now=1100;show();
  assert.deepEqual(values(),['0.100','0.100','—','—'],'Time advances before the first result');
  now=1200;await frame('echoSpline',1,200,12);now=1240;await frame('guarded',1,240,50);now=1300;await frame('echoSpline',2,300,18);
  now=1500;show();assert.deepEqual(values(),['0.300','0.500','18.0','50.0']);
  await clock(500,false);now=9000;show();
  assert.deepEqual(values(),['0.300','0.500','18.0','50.0'],'Pause excludes idle time');
  await clock(500,true);now=9100;show();
  assert.equal($('bComputeTimeValue').textContent,'0.600');
  await clock(99999,true,0);show();
  assert.equal($('bComputeTimeValue').textContent,'0.600','Stale runs cannot replace the clock');
  await frame('guarded',2,650,70);await clock(660,false);
  now=50000;state.mode='done';state.replay=true;state.selected=1;show('guarded');
  assert.deepEqual(values(),['0.300','0.650','18.0','70.0']);
  assert.equal($('interpolationComputeTimeValue').textContent,'0.650');
  assert.equal($('interpolationUpdateP95Value').textContent,'70.0');
  state.replay=false;state.selected=2;show();
  assert.deepEqual(values(),['0.300','0.650','18.0','70.0'],'Scrubbing does not rewind completed timers');
  assert.deepEqual(errors,[]);
});

test('cancellation freezes the computation clock and reset clears it before the next run',()=>{
  const {context,state,$}=runUiContext(2);let now=1000;
  Object.assign(context,{performance:{now:()=>now},percentile,hoverGeneration:0,hoverTimer:0,
    clearTimeout(){},stopReplay(){},map:{fit(){}},baselineMap:{fit(){}},densityMap:{fit(){}},contrastMap:{fit(){}}});
  context.document.hidden=true;state.workers=[];
  vm.runInContext(section('function computeElapsedMs','// Sweep diagnostics')+section('function cancel(','async function requestedServerJob('),context);
  context.syncComputeClock(100,true);now=1250;context.cancel(false);now=9000;
  context.renderComputeTimes('echoSpline','guarded','echoSpline',false);
  assert.equal($('computeTimeValue').textContent,'0.350');assert.equal($('primaryTimer').textContent,'0.350 s');
  assert.equal(state.computeClock.startedAt,null);assert.equal(state.mode,'cancelled');
  context.cancel(true);context.renderComputeTimes('echoSpline','guarded','echoSpline',false);
  assert.equal(state.computeClock,null);assert.equal($('computeTimeValue').textContent,'0.000');
  context.syncComputeClock(0,true);now=9250;context.renderComputeTimes('echoSpline','guarded','echoSpline',false);
  assert.equal($('computeTimeValue').textContent,'0.250','A new run cannot retain the cancelled run time');
});

test('P95 retains nearest-rank semantics independently of the elapsed computation clock',()=>{
  const {context,state,$}=runUiContext(20);context.percentile=percentile;
  vm.runInContext(section('function computeElapsedMs','// Sweep diagnostics'),context);
  const values=()=>['computeTimeValue','bComputeTimeValue','updateP95Value','bUpdateP95Value'].map(id=>$(id).textContent);
  const samples=times=>times.map((ms,i)=>({t:i+1,at:(i+1)*50,result:{ms}}));
  const first=Array.from({length:20},(_,i)=>i+1),second=first.map(v=>v*2).reverse();
  for(const independent of [true,false]){
    const [left,right]=independent?['echoSpline','guarded']:['guarded','baseline'];
    const load=(a,b)=>{
      state.methodFrames=independent?{[left]:samples(a),[right]:samples(b)}:null;
      state.frames=independent?[]:a.map((ms,i)=>({methods:{[left]:{ms},[right]:{ms:b[i]}}}));
      state.computeClock={elapsedMs:a.length*50,startedAt:null};
      context.renderComputeTimes(left,right,right,independent);
    };
    load([],[]);assert.deepEqual(values(),['0.000','0.000','—','—']);
    load(first,second);assert.deepEqual(values(),['1.000','1.000','19.0','38.0']);
    assert.equal($('interpolationComputeTimeValue').textContent,'1.000');
    assert.equal($('interpolationUpdateP95Value').textContent,'38.0');
    if(independent)assert.deepEqual(state.methodFrames[right].map(s=>s.result.ms),second,'Quantile computation must preserve snapshot order');
    for(const invalid of [undefined,null,NaN,Infinity,-1]){
      load([1,invalid],[2,4]);assert.deepEqual(values(),['0.100','0.100','—','4.0']);
    }
  }
});

test('generation progress fills the rear bar before computation fills the foreground bar',async()=>{
  const {context,state,$,posted,errors}=runUiContext(120);state.scenario=null;
  context.makeWorker=()=>({request:async()=>({})});
  context.controls();
  assert.equal($('generationProgress').max,120);assert.equal($('generationProgress').value,0);assert.equal($('runProgress').value,0);
  await context.receiveRunMessage({type:'progress',requestId:1,t:49,total:120},1);
  assert.equal($('generationProgress').value,49);assert.equal($('runProgress').value,0);
  assert.equal(state.frames.length,0,'Generated measurements are not completed estimates');
  await context.receiveRunMessage({type:'progress',requestId:0,t:100,total:120},0);
  assert.equal($('generationProgress').value,49,'Ignore stale jobs');
  await context.receiveRunMessage({type:'prepared',requestId:1,scenario:{input:{snapshots:120}},grid:{}},1);
  assert.equal($('generationProgress').value,120);assert.equal($('runProgress').value,0);
  for (let t=1;t<=45;t++) await context.receiveRunMessage({type:'frame',requestId:1,frame:{t},evaluation:{},next:t},1);
  assert.equal($('generationProgress').value,120);assert.equal($('runProgress').value,45);
  await context.receiveRunMessage({type:'status',requestId:1,mode:'paused',next:45,total:120},1);
  assert.equal($('generationProgress').value,120);assert.equal($('runProgress').value,45);
  assert.deepEqual(posted,[],'Displaying progress cannot schedule further computation');assert.deepEqual(errors,[]);
});

test('UI receives every background result without requesting or acknowledging any next snapshot',async()=>{
  const {context,state,$,posted,errors}=runUiContext();
  const frames=Array.from({length:120},(_,i)=>({t:i+1}));
  for (const [i,frame] of frames.entries()) {
    if (i===5) {state.selected=2;state.followLive=false;}
    await context.receiveRunMessage({type:'frame',requestId:1,frame,evaluation:{t:frame.t},next:i+1},1);
  }
  await context.receiveRunMessage({type:'status',requestId:1,mode:'done',next:120,total:120},1);
  assert.deepEqual(errors,[]);assert.deepEqual(posted,[],'Rendering is never an acknowledgement required by the worker');
  assert.deepEqual(state.frames,frames);assert.deepEqual(state.evaluations.map(e=>e.t),frames.map(f=>f.t));
  assert.equal(state.selected,2,'A manual selection survives background results');
  assert.equal(state.mode,'done');assert.equal(state.busy,false);assert.equal($('runProgress').value,120);
  assert.equal($('mapCanvas').dataset.fieldHash,'completed-hash');assert.match($('status').textContent,/Complete · 120/);
});

test('Pause, Step and Resume send explicit commands and wait for worker status before enabling another step',async()=>{
  const {context,state,$,posted,errors}=runUiContext(4);
  let now=100;context.performance={now:()=>now};
  context.commandRun('pause');
  assert.equal(state.mode,'paused');assert.equal(state.busy,true);assert.equal($('stepButton').disabled,true);
  context.commandRun('step');assert.equal(posted.length,1,'A pause request does not mean the worker has stopped yet');
  await context.receiveRunMessage({type:'frame',requestId:1,frame:{t:1},evaluation:{},next:1},1);
  assert.equal(state.mode,'paused');assert.equal(state.busy,true);assert.equal(state.frames.length,1,'Keep the snapshot already in flight');
  await context.receiveRunMessage({type:'status',requestId:1,mode:'paused',next:1,total:4},1);
  assert.equal(state.busy,false);assert.equal($('stepButton').disabled,false);
  now=5100;state.followLive=false;context.commandRun('step');context.commandRun('step');
  assert.equal(posted.length,2,'A second click cannot queue a duplicate single step');assert.equal(state.followLive,true);
  now+=40;await context.receiveRunMessage({type:'frame',requestId:1,frame:{t:2},evaluation:{},next:2},1);
  await context.receiveRunMessage({type:'status',requestId:1,mode:'paused',next:2,total:4},1);
  assert.equal(state.frames.length,2);assert.equal(state.busy,false);assert.equal(state.mode,'paused');
  now+=3000;context.commandRun('resume');
  assert.equal(state.mode,'running');assert.equal(state.busy,true);assert.equal($('stepButton').disabled,true);
  assert.deepEqual(posted,[{type:'pause',requestId:1},{type:'step',requestId:1},{type:'resume',requestId:1}]);
  now+=30;await context.receiveRunMessage({type:'frame',requestId:1,frame:{t:3},evaluation:{},next:3},1);
  assert.deepEqual(state.frameTimes,[0,40,70],'Timed playback excludes waiting for Step or Resume');
  assert.deepEqual(errors,[]);
});

test('hidden charts defer rendering and visibility return refreshes the current selection and sweep without advancing',()=>{
  const events=new Map(),drawn=[],sweeps=[],document={hidden:true,addEventListener:(name,fn)=>events.set(name,fn)};
  const state={selected:17,mode:'paused'};
  vm.runInNewContext(section('function renderSelected(','// Sweep diagnostics')+'\nrenderSelected();',{
    document,$:()=>assert.fail('Hidden chart rendering must be skipped'),
  });
  vm.runInNewContext(section("document.addEventListener('visibilitychange'","document.addEventListener('keydown'"),{
    document,state,controls(){},paintComputeClock(){},renderSelected:()=>drawn.push(state.selected),renderSweep:()=>sweeps.push('refreshed'),advance:()=>assert.fail('Visibility must not start computation'),
  });
  events.get('visibilitychange')();assert.deepEqual(drawn,[]);assert.deepEqual(sweeps,[]);
  document.hidden=false;events.get('visibilitychange')();
  assert.deepEqual(drawn,[17]);assert.deepEqual(sweeps,['refreshed']);assert.equal(state.mode,'paused');
});

test('hidden result receipt keeps every frame while deferring controls, progress and status DOM work',async()=>{
  const {context,state,$,posted,errors}=runUiContext(4),events=new Map();
  context.document.hidden=true;
  context.document.addEventListener=(name,fn)=>events.set(name,fn);
  context.renderSweep=()=>{};
  context.$=()=>assert.fail('A hidden per-snapshot update must not touch controls or status');
  vm.runInContext(section('const notice =','function installSidebarControls()')
    +section("document.addEventListener('visibilitychange'","document.addEventListener('keydown'"),context);
  await context.receiveRunMessage({type:'progress',requestId:1,t:4,total:4},1);
  for(let t=1;t<=4;t++) await context.receiveRunMessage({type:'frame',requestId:1,frame:{t},evaluation:{t},next:t},1);
  assert.deepEqual(errors,[]);assert.deepEqual(posted,[]);
  assert.equal(state.generatedSnapshots,4);assert.equal(state.next,4);
  assert.deepEqual(state.evaluations.map(e=>e.t),[1,2,3,4]);
  assert.equal(state.notice,'Comparing methods 4 / 4');
  context.$=$;context.document.hidden=false;
  events.get('visibilitychange')();
  assert.equal($('runProgress').value,4);assert.equal($('generationProgress').value,4);
  assert.equal($('status').textContent,'Comparing methods 4 / 4');
  assert.equal($('timeSlider').disabled,true,'Visibility changes must not unlock an unfinished run');
});

test('server connection failure blocks both comparison and sweep instead of using browser computation',()=>{
  const {context,state,$}=runUiContext();
  state.mode='idle';state.connecting=true;context.controls();
  assert.equal($('runButton').disabled,true);assert.equal($('stepButton').disabled,true);assert.equal($('sweepButton').disabled,true);
});

test('failed server commands recover actual controls without cancelling the job',async()=>{
  const {context,state,$,posted,errors}=runUiContext(4);state.server={};state.mode='paused';state.busy=false;
  context.commandRun('resume');assert.equal(state.mode,'running');assert.equal($('pauseButton').disabled,true);
  await context.receiveRunMessage({type:'command-error',command:'resume',message:'Network error',job:{status:'paused'},requestId:1},1);
  assert.equal(state.mode,'paused');assert.equal(state.busy,false);assert.equal($('stepButton').disabled,false);
  context.commandRun('step');
  await context.receiveRunMessage({type:'command-error',command:'step',message:'Network error',job:null,recoveryError:'Offline',requestId:1},1);
  assert.equal(state.mode,'paused');assert.equal(state.busy,false);assert.match($('status').textContent,/reload to reconnect/);
  assert.deepEqual(posted.map(p=>p.type),['resume','step']);assert.deepEqual(errors,[]);
});

test('stale worker notifications cannot change a cancelled or replacement run',async()=>{
  const {context,state,$,posted,errors}=runUiContext();
  const original={...state};state.generation=2;state.mode='cancelled';state.busy=false;
  for (const data of [
    {type:'progress',t:70,total:120},
    {type:'prepared',scenario:{input:{snapshots:120}},grid:{}},
    {type:'frame',frame:{t:1},evaluation:{},next:1},
    {type:'status',mode:'done',next:120,total:120},
    {type:'error',message:'Late worker error'},
  ]) {
    await context.receiveRunMessage({...data,requestId:1},1);
    await context.receiveRunMessage({...data,requestId:1},2);
  }
  assert.deepEqual(errors,[]);assert.deepEqual(posted,[]);
  assert.equal(state.frames,original.frames);assert.equal(state.evaluations,original.evaluations);assert.equal(state.scenario,original.scenario);
  assert.equal(state.frames.length,0);assert.equal(state.next,0);assert.equal(state.selected,0);assert.equal(state.mode,'cancelled');
  assert.equal($('mapCanvas').dataset.fieldHash,undefined);
});

test('cancellation during result hashing cannot overwrite the next run completion state',async()=>{
  const {context,state,$,errors}=runUiContext(1);let release;
  state.frames=[{t:1}];state.next=1;
  context.hashField=()=>new Promise(resolve=>{release=resolve;});
  const done=context.receiveRunMessage({type:'status',requestId:1,mode:'done',next:1,total:1},1);
  assert.equal(state.mode,'done');assert.equal(typeof release,'function');
  state.generation++;state.mode='running';$('status').textContent='New run';
  release('old-result-hash');await done;
  assert.equal($('mapCanvas').dataset.fieldHash,undefined);assert.equal($('status').textContent,'New run');
  assert.equal(state.mode,'running');assert.deepEqual(errors,[]);
});

test('out-of-order results fail explicitly rather than mislabelling the measured prefix',async()=>{
  const {context,state,errors}=runUiContext();
  await context.receiveRunMessage({type:'frame',requestId:1,frame:{t:2},evaluation:{},next:2},1);
  assert.equal(errors.length,1);assert.match(errors[0].message,/Out-of-order/);
  assert.equal(state.frames.length,0);assert.equal(state.evaluations.length,0);assert.equal(state.next,0);
});

test('initial interpolation settings honor reproducible share links', async()=>{
  const {JSDOM}=await import('jsdom');
  const html=readFileSync(new URL('../../drf.html',import.meta.url),'utf8');
  const {window}=new JSDOM(html);
  const restore=section('if (location.search) {','fillSettings(initialInput);');
  const controls=window.document.querySelector('.interpolation-controls');
  const markup=controls.innerHTML;
  for(const [query,expected,on] of [['','checked',true],['extended','extended',true],['off','checked',false],
    ['unknown','checked',true],['hermite','hermite',true],['centre','centre',true],['linear','linear',true]]){
    controls.innerHTML=markup;
    const $=id=>window.document.getElementById(id);
    vm.runInNewContext(restore,{location:{search:query?'?interpolation='+query:''},$,URLSearchParams,Option:window.Option});
    const select=$('interpolationKind');
    assert.deepEqual([...select.options].filter(o=>!o.hidden).map(o=>o.value),['checked','extended']);
    assert.equal(select.value,expected);
    assert.equal($('showInterpolation').checked,on);
  }
  window.close();
});


test('shared links retain the effective family settings and restore a saved range-rate comparison',async()=>{
  const {JSDOM}=await import('jsdom');
  const {window}=new JSDOM(readFileSync(new URL('../../drf.html',import.meta.url),'utf8'),
    {url:'file:///example/drf.html',runScripts:'outside-only'});
  try{
    const $=id=>window.document.getElementById(id),state={};
    const scene=normalizeInput({vehicles:3,scene:'paper-upper',rightMethod:'pair-extra-trees',seed:27});
    Object.assign(window,{$,form:$('settings'),state,PAPER_SETTINGS,spatialInitializer,normalizeInput,echoProtocol,canonicalRightMethod,isSplineSlam,usesUpperTrainedSlam,
      renderThresholdProtocol:()=>{},notice:m=>assert.fail(m)});
    $('shareDialog').showModal=()=>{};
    Object.assign(window,{apLabel,liveAPMode,slamVariantName});
    window.eval(section('function fillSettings(','function createLocalWorker('));
    window.eval(section("$('shareButton').onclick","$('closeShare').onclick"));
    for(const historic of [false,true]){
      state.scenario={input:scene};state.protocol=echoProtocol(scene);
      if(historic){
        delete state.protocol.echoSpline.parameters.initializer;
        delete state.protocol.guarded.mapUpdateStride;delete state.protocol.guarded.warmupFrames;
      }
      await $('shareButton').onclick();
      const url=new URL($('shareLink').value),input=JSON.parse(decodeURIComponent(url.hash.slice(4)));
      assert.equal(input.splineInitializer,historic?'range-rate':spatialInitializer);
      assert.equal(input.pairMapStride,historic?1:3);assert.equal(input.pairWarmupFrames,historic?0:15);
      window.fillSettings(input);
      assert.deepEqual({...window.settings()},input);
    }
  }finally{window.close();}
});
