import test from 'node:test';
import assert from 'node:assert/strict';
import {createHash} from 'node:crypto';
import {createVehicleSelector} from '../../drf/echo-vehicle-selection/index.mjs';
import {contact} from '../../drf/echo-vehicle-selection/contact.mjs';
import {createSchedule} from '../../drf/echo-vehicle-selection/schedule.mjs';
import {simulatorPageSettings} from '../../drf/experiment-settings.mjs';
import {createSceneGeometry,normalizeInput,generateSnapshot} from '../../drf/scenario.mjs';

test('The mirror ray to (6,8) crosses the horizontal wall y=5 at x=3.75',()=>{
  for(const [a,b] of [[[0,0],[6,2]],[[6,2],[0,0]]]){
    assert.deepEqual(contact(a,b,[{dHat:25},{dHat:6},{dHat:10}]),[3.75,5,.8]);
    assert.equal(contact(a,b,[]),undefined);
    assert.equal(contact(a,b,[{dHat:5}]),undefined);
  }
});

test('Require one return per scheduled edge and reject invalid packets before reading any paths',()=>{
  const s=createVehicleSelector({sigmaP:.2,sigmaD:.4});
  const xy=Array.from({length:10},(_,i)=>[i,Math.floor(i/2)]);
  assert.throws(()=>s.select(2,xy));
  assert.throws(()=>s.select(1,xy.slice(1)));
  assert.throws(()=>s.observe({t:0,configs:[]}));
  const ids=s.select(1,xy);
  assert.deepEqual(ids,[8,9,6,7,4]); // Equal heights break ties by ID.
  const configs=[];
  let reads=0;
  for(const i of ids)for(const j of ids)if(i<j)configs.push({
    i:i+1,j:j+1,pHat_i:xy[i],pHat_j:xy[j],get paths(){reads++;return []}
  });
  ids.fill(0); // The caller cannot rewrite the pending acquisition.
  assert.throws(()=>s.select(2,xy));
  assert.throws(()=>s.observe({t:2,configs}));
  assert.throws(()=>s.observe({t:1,configs:configs.slice(1)}));
  assert.throws(()=>s.observe({t:1,configs:[...configs.slice(1),configs[1]]}));
  assert.throws(()=>s.observe({t:1,configs:[...configs.slice(1),{i:1,j:2}]}));
  assert.equal(reads,0);
  s.observe({t:1,configs});
  assert.equal(reads,10);
  assert.throws(()=>s.observe({t:1,configs}));
  assert.equal(s.select(2,xy).length,5);
});

test('Vehicle selection preserves at least six links and supports the full 120-tick simulator horizon',()=>{
  const s=createVehicleSelector({sigmaP:.2,sigmaD:.4});
  let previous;
  for(let t=1;t<=120;t++){
    const xy=Array.from({length:10},(_,i)=>[t+i,Math.sin(t*.1+i)]);
    const ids=s.select(t,xy);
    assert.equal(new Set(ids).size,5);
    if(previous)assert.ok(ids.filter(i=>previous.includes(i)).length>=4);
    const configs=[];
    for(const i of ids)for(const j of ids)if(i<j)configs.push({
      i:i+1,j:j+1,pHat_i:xy[i],pHat_j:xy[j],paths:t%3?[{dHat:35}]:[]
    });
    s.observe({t,configs});
    previous=ids;
  }
});

test('An unordered reference bank exposes paths only from the ten committed links',()=>{
  const schedule=createSchedule({wallSide:'upper',vehicles:10,sigmaP:.2,sigmaD:.4});
  const xy=Array.from({length:10},(_,i)=>[i,i%2]);
  const configs=[];
  let reads=0;
  for(let i=0;i<10;i++)for(let j=i+1;j<10;j++)configs.push({
    i:i+1,j:j+1,pHat_i:xy[i],pHat_j:xy[j],get paths(){
      assert.ok(i%2&&j%2,'unscheduled pair read');
      reads++;return [];
    }
  });
  const {wire,selectedVehicles}=schedule({t:1,configs:configs.reverse()});
  assert.deepEqual(selectedVehicles,[2,4,6,8,10]);
  assert.equal(reads,10);
  assert.equal(wire.configs.length,10);
  assert.deepEqual(wire.configs.map(c=>[c.i,c.j]),[[2,4],[2,6],[2,8],[2,10],[4,6],[4,8],[4,10],[6,8],[6,10],[8,10]]);
});

// SHA-256 of the 100 sorted, zero-based ID sets from the frozen Adaptive5
// traces. These check reproducibility; the geometric expectation above is independent.
for(const [sigmaP,digest] of [
  [0,'1c32c0c20b9a24c0a076254640722f4e179ac714cb9cbb861014a36669cac41d'],
  [.2,'40a09124fb038db08751013d7f527d553bc039136862173d70686e5e382e1443']
])test('Frozen ten-vehicle schedule, position SD '+sigmaP+' m',()=>{
  const input=simulatorPageSettings({scene:'layered',wallSide:'upper',vehicles:10,snapshots:100,
    sigmaP,sigmaD:.4,sigmaM:6,deltaM:20,sigmaDGeometry:.33,deltaD:4,roughness:0,
    lambda0:0,cellStep:.02,resolution:.6,specular:true,grid:150,band:4,perimeter:'exact',seed:1524200004,
    route:'random',speedProfile:'variable',splineInitializer:'spatial-tangent-20261204',
    rightMethod:'wmp',computeDevice:'cpu',echoBackend:'cpu'});
  const geometry=createSceneGeometry(normalizeInput(input)),schedule=createSchedule(input);
  const trace=[];
  for(let t=1;t<=100;t++){
    const {wire}=generateSnapshot(input,geometry.spans,t,geometry.wallModel);
    trace.push(schedule(wire).selectedVehicles.map(i=>i-1));
  }
  assert.equal(createHash('sha256').update(JSON.stringify(trace)).digest('hex'),digest);
});
