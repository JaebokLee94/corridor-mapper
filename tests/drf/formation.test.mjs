import test from 'node:test';
import assert from 'node:assert/strict';
import {formation,compose} from '../../drf/upper-trained/general/formation/state.mjs';
import {scan} from '../../drf/upper-trained/general/formation/scan.mjs';
import {createTransport} from '../../drf/upper-trained/general/formation/transport.mjs';
import {createFormationUpdate} from '../../drf/upper-trained/general/formation/receiver.mjs';

test('proper rotation and translation are independent of the body deformation',()=>{
  const step=formation(),echoes=[[],[],[]];
  step([[0,0],[3,0],[0,3]],echoes,[3,3,Math.sqrt(18)]);
  const next=step([[4,2],[4,5],[1,2]],echoes,[3,3,Math.sqrt(18)]);
  assert(Math.abs(next.f.theta-Math.PI/2)<1e-12);
  assert.deepEqual(next.f.c,[3,3]);
  // A common offset plus an infinitesimal rotation has no non-rigid part.
  const rigid=next.f.q.map(([x,y])=>[2-y,3+x]);
  const p=compose(next,[1,-1,-next.f.radius*Math.PI/2],rigid);
  for(const [i,[x,y]] of [[3,1],[6,1],[3,4]].entries())
    assert(Math.hypot(x-p[i][0],y-p[i][1])<1e-12);
});

test('a horizontal reflector cannot constrain common x translation',()=>{
  const p=[[40,1],[44,1],[48,1]];
  // Exact image-source distances for y=0 and a horizontal mirror at y=20.
  const echoes=[4,8,4].map(dx=>[Math.hypot(dx,40)]);
  const u=scan(p,echoes,[[[0,20],[50,20]]]);
  assert(Math.abs(u[0])<1e-8&&Math.abs(u[1]+1)<1e-5);
  assert.deepEqual(scan(p,echoes,[]),Array(12).fill(0));
});

test('uniform logits average the supported physical proposals only',()=>{
  const weights={};
  for(const [name,n,d] of [['first',20,52],['head',3,20],...[0,1,2,3].map(i=>['blocks.'+i,20,60])]){
    weights[name+'.weight']=Array.from({length:n},()=>Array(d).fill(0));
    weights[name+'.bias']=Array(n).fill(0);
  }
  const update=createTransport({mean:Array(52).fill(0),std:Array(52).fill(1),weights});
  const prior=new Float64Array(101).fill(12);
  prior[0]=NaN;
  const features=Array.from({length:101},(_,i)=>{
    const v=Array(48).fill(0);
    v[0]=1;v[1]=10;v[2]=i===1?0:1;v[47]=14;
    return v;
  });
  // At x=0 the old fit is absent, x=1 has no new fit, x=2 has all three.
  const d=update(prior,features);
  assert.deepEqual(Array.from(d.slice(0,3)),[2,0,2]);
  prior[2]=11;
  assert(Math.abs(update(prior,features)[2]-7/3)<1e-6);
});

test('ordered and permuted range packets give identical forward-only pose updates',()=>{
  const a=createFormationUpdate(10),b=createFormationUpdate(10);
  const configs=[],slamDirectRanges=[];
  for(let i=1;i<=10;i++)for(let j=i+1;j<=10;j++){
    configs.push({i,j,paths:[{dHat:Math.hypot(i-j,40)}]});
    slamDirectRanges.push({i,j,dHat:j-i});
  }
  const report={estimatedPoses:Array.from({length:10},(_,i)=>[i,0]),curves:[]};
  const run=t=>a({t,configs,slamDirectRanges},report);
  const reverse=t=>b({t,configs:configs.slice().reverse(),slamDirectRanges:slamDirectRanges.slice().reverse()},report);
  assert.deepEqual(run(1),reverse(1));
  const second=run(2);
  assert.deepEqual(second,reverse(2));
  assert(second.estimatedPoses.every(([x],i)=>x>i));
  assert.deepEqual(report.estimatedPoses[0],[0,0]);
});
