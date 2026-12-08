import test from 'node:test';
import assert from 'node:assert/strict';
import {createRecovery} from '../../drf/upper-trained/general/spaced-direct/receiver.mjs';

const anchor=[2.123456789,8.5];
function packet(t,n,present=()=>true){
 const q=Array.from({length:n},(_,i)=>[1.33*(i%3),1.7*Math.floor(i/3)+(i%2)]);
 const configs=[],slamDirectRanges=[];
 for(let i=0;i<n;i++)for(let j=i+1;j<n;j++){
  configs.push({i:i+1,j:j+1,paths:[]});
  if(present(i,j))slamDirectRanges.push({i:i+1,j:j+1,dHat:Math.hypot(q[i][0]-q[j][0],q[i][1]-q[j][1])});
 }
 return {t,configs,slamDirectRanges,...(t===1?{slamAnchorStart:anchor.slice()}:{})};
}
const receiver=(wallMode,n,directRefit=false)=>createRecovery({directRefit,mode:'spline-slam-range',wallMode,vehicles:n,finalT:5});

test('registration waits for a constrained direct-range graph and preserves forward motion after link loss',()=>{
 for(const route of ['upper','random','straight']){
  const m=receiver(route,3),first=m.step(packet(1,3,()=>false));
  assert.deepEqual(first.estimatedPoses,[anchor,null,null]);
  const registered=m.step(packet(2,3)),absent=m.step(packet(3,3,()=>false));
  assert(registered.estimatedPoses[0][0]>anchor[0]);
  assert(registered.estimatedPoses.every(p=>p.every(Number.isFinite)));
  assert(absent.estimatedPoses.every((p,i)=>p.every(Number.isFinite)&&p[0]>registered.estimatedPoses[i][0]));
  assert.deepEqual(absent.curves,[]);
 }
});

test('partial ten-vehicle registration uses only ranges and the surveyed V1 start',()=>{
 const sparse=packet(1,10,(i,j)=>!(i===1&&j===4));
 const a=receiver('random',10),b=receiver('random',10);
 const extra={...sparse,slamAnchorHeadingRad:2,slamKnownStarts:Array(10).fill([-100,-100]),
  configs:sparse.configs.map(c=>({...c,pHat_i:[999,999],pHat_j:[-999,-999]}))};
 const first=a.step(sparse);
 assert.deepEqual(first,b.step(extra));
 assert.deepEqual(first.estimatedPoses[0],anchor);
 assert(first.estimatedPoses.every(p=>p.every(Number.isFinite)));
 const next=packet(2,10);assert.deepEqual(a.step(next),b.step(next));
});

test('archived spaced fleet uses the same receiver in all upper route selectors',()=>{
 const estimators=['upper','random','straight'].map(route=>receiver(route,3));
 for(let t=1;t<=5;t++){
  const w=packet(t,3);
  for(const pair of w.configs)pair.paths=[{dHat:23+t/2+pair.i+pair.j}];
  const a=estimators.map(m=>m.step(w));assert.deepEqual(a[0],a[1]);assert.deepEqual(a[0],a[2]);
 }
});


test('near-wall Direct constrains V1 and falls back to the native measured graph when a link is missing',()=>{
 for(const route of ['upper','random','straight']){
  const m=receiver(route,3,true), masked=receiver(route,3,true);
  let last;
  for(let t=1;t<=5;t++){
   const w=packet(t,3,(i,j)=>t!==3 || j!==2);
   if(t===4)delete w.slamDirectRanges;
   const poses=m.step(w).estimatedPoses;
   const poison={...w,slamKnownStarts:Array(3).fill([-999,999]),slamAnchorHeadingRad:3};
   assert.deepEqual(poses,masked.step(poison).estimatedPoses);
   if(route==='straight' && t<=2)assert.equal(poses[0][1],anchor[1]);
   if(t===1)assert.deepEqual(poses[0],anchor);
   else assert(poses.every((p,i)=>p[0]>last[i][0]));
   assert(poses.every(p=>p.every(Number.isFinite)));
   last=poses;
  }
  const late=receiver(route,3,true);
  assert.deepEqual(late.step(packet(1,3,()=>false)).estimatedPoses,[anchor,null,null]);
  assert(late.step(packet(2,3)).estimatedPoses.every(p=>p.every(Number.isFinite)));
 }
});

test('straight-lane range fit preserves a known translating formation and ignores an incomplete graph', async()=>{
 const {StraightLanes}=await import('../../drf/upper-trained/general/spaced-direct/straight-lanes.mjs');
 const ref=[[2,1],[5,5],[7,2]], lanes=new StraightLanes(3);
 for(let t=1;t<=8;t++){
  const poses=ref.map(([x,y])=>[x+.7*(t-1),y]);
  const w={t,slamDirectRanges:[]}; if(t===1)w.slamAnchorStart=poses[0];
  for(let i=0;i<3;i++)for(let j=i+1;j<3;j++)w.slamDirectRanges.push({i:i+1,j:j+1,
   dHat:Math.hypot(poses[i][0]-poses[j][0],poses[i][1]-poses[j][1])});
  const result=lanes.step(w,poses);
  assert(result.every(([x,y],i)=>x===poses[i][0] && Math.abs(y-poses[i][1])<1e-10));
 }
 assert.equal(lanes.step({t:9,slamDirectRanges:[]},ref),ref);
});

test('random ten-vehicle Direct uses one survey and stays forward through a lost link', async()=>{
 const {createUpperTrained}=await import('../../drf/upper-trained/index.mjs');
 const setup={vehicles:10,wallMode:'random',direct:true,directRefit:true,general:true,spaced:true,finalT:12};
 const normal=await createUpperTrained(setup),extra=await createUpperTrained(setup);
 let previous;
 for(let t=1;t<=setup.finalT;t++){
  const wire=packet(t,10,(i,j)=>t!==7 || i!==0 || j!==1);
  for(const pair of wire.configs)pair.paths=[{dHat:30+.3*t+pair.i+pair.j}];
  const actual=normal.step(wire);
  const unrelated={...wire,slamKnownStarts:Array.from({length:10},()=>[-1000,800]),speed:900,
   configs:wire.configs.map(row=>({...row,pHat_i:[999,999],pHat_j:[-999,-999]}))};
  if(t===1)unrelated.slamAnchorHeadingRad=2;
  assert.deepEqual(actual,extra.step(unrelated));
  assert(actual.estimatedPoses.every(p=>p?.every(Number.isFinite)));
  if(previous)assert(actual.estimatedPoses.every((p,i)=>p[0]>=previous[i][0]));
  else assert.deepEqual(actual.estimatedPoses[0],anchor);
  previous=actual.estimatedPoses;
 }
});
