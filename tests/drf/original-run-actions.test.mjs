import test from 'node:test';
import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import vm from 'node:vm';
import { simulatorPageSettings as normalizeInput } from '../../drf/experiment-settings.mjs';

const source = readFileSync(new URL('../../drf/app.mjs', import.meta.url), 'utf8');
const html = readFileSync(new URL('../../drf.html', import.meta.url), 'utf8');
const start = source.indexOf('function controls()'), end = source.indexOf('function updateRunProgress()', start);
assert.ok(start >= 0 && end > start);
const actionIds = ['runButton', 'pauseButton', 'stepButton', 'cancelButton'];

function fixture() {
  const nodes = new Map(), state = { mode:'idle', scenario:null, frames:[], selected:0, sweepRuns:[], valid:false, busy:false };
  const document = { body:{ dataset:{} }, activeElement:null, createElement:()=>({}) };
  const $ = id => {
    if (!nodes.has(id)) nodes.set(id, { id, hidden:false, disabled:false, dataset:{}, value:'', options:[],
      replaceChildren(...options){this.options=options;this.value=options[0]?.value ?? '';},
      focus(){ document.activeElement = this; } });
    return nodes.get(id);
  };
  $('sweepSettings').elements = [];
  const context = vm.createContext({ state, $, form:{ elements:[] }, document, updateRunProgress(){} });
  vm.runInContext(source.slice(start, end), context);
  return { state, $, document, update:context.controls };
}

test('original run area shows only Run initially and switches to the active controls without changing their permissions', () => {
  for (const id of actionIds) {
    const tag = html.match(new RegExp(`<button\\b[^>]*id="${id}"[^>]*>`))?.[0];
    assert.ok(tag, id);
    assert.equal(/\shidden(?:\s|>|=)/.test(tag), id !== 'runButton', `${id}: initial HTML visibility`);
  }
  const activeActions = ['pauseButton', 'stepButton', 'cancelButton'];
  const cases = [
    { name:'idle', input:{ mode:'idle' }, shown:['runButton'], disabled:[false,true,false,true], label:'Pause' },
    { name:'preparing', input:{ mode:'running', busy:true }, shown:activeActions, disabled:[true,true,true,false], label:'Pause' },
    { name:'running', input:{ mode:'running', scenario:{}, busy:true }, shown:activeActions, disabled:[true,false,true,false], label:'Pause' },
    { name:'paused', input:{ mode:'paused', scenario:{} }, shown:activeActions, disabled:[true,false,false,false], label:'Resume' },
    { name:'pending pause', input:{ mode:'paused', scenario:{}, busy:true, pendingCommand:'pause' }, shown:activeActions, disabled:[true,true,true,false], label:'Resume' },
    { name:'preparing one step', input:{ mode:'paused', busy:true }, shown:activeActions, disabled:[true,true,true,false], label:'Resume' },
    { name:'complete', input:{ mode:'done' }, shown:['runButton'], disabled:[false,true,false,true], label:'Pause' },
    { name:'cancelled', input:{ mode:'cancelled' }, shown:['runButton'], disabled:[false,true,false,true], label:'Pause' },
    { name:'connecting', input:{ mode:'idle', connecting:true }, shown:['runButton'], disabled:[true,true,true,true], label:'Pause' },
    { name:'sweeping', input:{ mode:'idle', sweep:{} }, shown:['runButton'], disabled:[true,true,true,true], label:'Pause' },
  ];
  for (const item of cases) {
    const { state, $, update } = fixture(); Object.assign(state, item.input); update();
    assert.deepEqual(actionIds.filter(id => !$(id).hidden), item.shown, `${item.name}: visible actions`);
    assert.deepEqual(actionIds.map(id => $(id).disabled), item.disabled, `${item.name}: existing permission rules`);
    assert.equal($('newMapRun').disabled, $('runButton').disabled, item.name);
    assert.equal($('pauseButton').textContent, item.label, `${item.name}: pause/resume label`);
  }
});

test('run-state transitions reuse the original action buttons and their event handlers', () => {
  const { state, $, update } = fixture();
  const buttons = actionIds.map($), handlers = buttons.map((button, index) => button.onclick = () => index);
  state.scenario = {}; state.frames = [{ t:1 }]; state.selected = 1;
  for (const mode of ['idle', 'running', 'paused', 'running', 'done', 'running', 'cancelled']) {
    state.mode = mode; state.busy = mode === 'running'; update();
    for (const [index, id] of actionIds.entries()) {
      assert.equal($(id), buttons[index], `${mode}: preserve ${id}`);
      assert.equal($(id).onclick, handlers[index], `${mode}: preserve ${id} handler`);
    }
    assert.equal(state.frames.length, 1); assert.equal(state.selected, 1);
  }
});

test('focus moves only when its action disappears and never lands on a disabled preparation action', () => {
  const { state, $, document, update } = fixture();
  update(); $('runButton').focus();
  state.mode = 'running'; state.busy = true; update();
  assert.equal(document.activeElement, $('cancelButton'), 'Cancel is the only available action while preparing');
  state.scenario = {}; update();
  assert.equal(document.activeElement, $('cancelButton'), 'Progress updates do not steal focus from a visible action');
  state.mode = 'cancelled'; state.busy = false; update();
  assert.equal(document.activeElement, $('runButton'));
  state.mode = 'running'; state.busy = true; update();
  assert.equal(document.activeElement, $('pauseButton'));
  state.mode = 'done'; state.busy = false; update();
  assert.equal(document.activeElement, $('runButton'));
  const other = { id:'unrelated-control' }; document.activeElement = other;
  state.mode = 'running'; update();
  assert.equal(document.activeElement, other, 'Changing run controls must not move focus from another part of the page');
});


test('preview and Run use the same hidden route and scene identity',()=>{
  for(const route of ['free','random','straight']){
    const state={unshownSettings:{route},pendingInput:null};
    const fields={seed:'17',scene:'layered',wallSide:'upper',sigmaD:'.4',rightMethod:'spline-slam'};
    if(route==='free')Object.assign(fields,{vehicles:'10',snapshots:'100',speedProfile:'variable',apMode:'off',
      leftMethod:'spline-slam-range',rightMethod:'spline-slam-range:motion'});
    const form={elements:{namedItem:name=>({value:fields[name],checked:true})},reportValidity:()=>true};
    const generated=[];
    class FormData { *[Symbol.iterator](){yield* Object.entries(fields);} }
    const context=vm.createContext({state,form,FormData,normalizeInput,notice:assert.fail,
      createSceneGeometry:input=>{generated.push({...input});return {walls:[],domain:[0,100,-20,50]};}});
    vm.runInContext(source.slice(source.indexOf('function sceneFormInput()'),source.indexOf('function createLocalWorker')),context);
    vm.runInContext(source.slice(source.indexOf('function sceneViewKey('),source.indexOf('function renderSelected(')),context);
    context.previewWalls();
    const input=context.settings();
    assert.equal(input.route,route);assert.equal(generated[0].route,route);
    state.pendingInput=input;context.previewWalls();
    assert.equal(generated.length,1,'Run reuses the accepted preview wall');
    if(route==='free'){
      fields.apMode='uniform24';
      state.pendingInput=context.settings();
      assert.equal(state.pendingInput.apMode,'uniform24');
      context.previewWalls();
      assert.equal(generated.length,1,'Adding AP ranges does not reframe either Direct map');
    }
    assert.equal(context.sceneViewKey({...input,sigmaD:'.7'}),context.sceneViewKey(input));
    state.pendingInput={...input,seed:'18'};context.previewWalls();
    assert.equal(generated.length,2);
  }
});

test('starting and repeating Run clears results while retaining the selected field viewport',async()=>{
  const input={seed:17,route:'random'}, bounds=[5,30,-4,10], packets=[];
  const view={fit(){assert.fail('Run must not reset the current camera');}};
  const state={mode:'done',workers:[],frames:[{t:1}],generation:0};
  const context=vm.createContext({state,settings:()=>input,location:{},clearTimeout,hoverTimer:null,hoverGeneration:0,
    stopReplay(){},diagnosticView:{reset(){}},$:()=>({removeAttribute(){}}),controls(){},renderSelected(){},
    map:view,baselineMap:view,densityMap:view,contrastMap:view,notice(){},fail:assert.fail,
    currentHeatmapBounds:()=>bounds,createWorker:()=>({postMessage:packet=>packets.push(packet),terminate(){}})});
  vm.runInContext(source.slice(source.indexOf('function cancel('),source.indexOf('async function requestedServerJob')),context);
  vm.runInContext(source.slice(source.indexOf('async function prepare('),source.indexOf('function fail(')),context);
  for(let i=0;i<2;i++){
    await context.prepare();
    assert.equal(state.mode,'running');assert.equal(state.frames.length,0);
    assert.deepEqual(packets[i].viewBounds,bounds);assert.equal(packets[i].input,input);
    state.mode='done';state.frames.push({t:1});
  }
});
