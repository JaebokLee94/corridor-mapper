import test from 'node:test';
import assert from 'node:assert/strict';
import {formation,compose} from '../../drf/upper-trained/general/formation/state.mjs';
import {scan} from '../../drf/upper-trained/general/formation/scan.mjs';
import {createTransport} from '../../drf/upper-trained/general/formation/transport.mjs';
import {createFormationUpdate} from '../../drf/upper-trained/general/formation/receiver.mjs';
import {fuseMotion} from '../../drf/upper-trained/general/formation/direction.mjs';
import {createFormationFilter} from '../../drf/upper-trained/general/formation/infer.mjs';
import motion from '../../drf/upper-trained/general/formation/motion-weights.mjs';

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

test('position and displacement use direction-dependent precision, including correlation',()=>{
  // Absolute (0,0) vs propagated (5,5). The first covariance is diag(4,1),
  // the second diag(1,4), so the two independent weighted means are 4 and 1.
  const v=[0,0,.3,2,1,Math.log(2),0,0,0,Math.log(2),0];
  assert.deepEqual(fuseMotion(v,[3,4]),[4,1,.3]);
  // With R=[[1,.5],[.5,1]], Q=I, R(R+I)^-1 [15,0] = [7,2].
  const b=[0,0,0,15,0,0,0,Math.atanh(.5/.92),0,0,0];
  const [x,y]=fuseMotion(b,[0,0]);
  assert(Math.hypot(x-7,y-2)<1e-12);
});

test('a flat wall contributes no local tangent information after eliminating heading',()=>{
  const p=[[40,1],[44,1],[48,1]],r=[4,8,4].map(d=>[Math.hypot(d,40)]);
  const u=scan(p,r,[[[0,20],[50,20]]],true);
  assert.equal(u.length,19);
  assert(Math.abs(u[12])+Math.abs(u[13])<1e-10 && u[14]>0);
  assert.deepEqual(u.slice(0,12),scan(p,r,[[[0,20],[50,20]]]));
});

test('refitting the observed prefix never changes issued positions or the forward state',()=>{
  for(const ranges of [[4,8,4],null]){
    const make=()=>createFormationFilter(motion,{forward:true});
    const a=make(),b=make(),issued=[];
    const r=[4,8,4].map(v=>[Math.hypot(v,40)]);
    for(let t=0;t<6;t++){
      const p=[[40+t,1],[44+t,1],[48+t,1]],lines=t?[[[0,20],[65,20]]]:[];
      const q=a(p,r,ranges,lines);
      issued.push(q);
      assert.deepEqual(q,b(p,r,ranges,lines));
      const before=structuredClone(issued),rows=a.mapPoses();
      assert.equal(rows.length,t+1);
      assert.deepEqual(rows[0],issued[0]);
      assert.deepEqual(rows,a.mapPoses());
      assert.deepEqual(issued,before);
      assert(rows.flat(2).every(Number.isFinite));
      for(let j=1;j<rows.length;j++)assert(rows[j].every(([x],i)=>x>rows[j-1][i][0]));
    }
    assert.deepEqual(a.mapPoses(),b.mapPoses());
  }
});

import {bundleCorrection} from '../../drf/upper-trained/general/formation/bundle.mjs';
import drift from '../../drf/upper-trained/general/formation/drift-weights.mjs';

test('joint wall update respects the flat reflector image source and gaps',()=>{
  const poses=[[20,0],[24,0]],d=Math.hypot(4,20);
  const rows=Array.from({length:25},()=>({poses,edges:[[0,1,d,1]]}));
  const flat=[[[0,10],[100,10]]];
  assert(bundleCorrection(flat,rows,2).every(y=>Math.abs(y)<1e-10));
  assert(bundleCorrection([[[0,9],[100,9]]],rows,2)[22]>0);
  assert(bundleCorrection([[[0,11],[100,11]]],rows,2)[22]<0);
  const gap=[[[0,10],[18,10]],[[26,10],[100,10]]];
  assert(bundleCorrection(gap,rows,2).every(y=>y===0));
  assert(bundleCorrection(flat,[{poses,edges:[]}],2).every(y=>y===0));
});

test('shared drift filter preserves issued poses across prefix refits',()=>{
  const run=createFormationFilter(drift,{forward:true});
  const rerun=createFormationFilter(drift,{forward:true});
  const prior=[[[0,20],[100,20]]],r=[4,8,4];
  const echoes=r.map(d=>[Math.hypot(d,40)]);
  let saved,initial;
  for(let t=0;t<26;t++){
    const p=[[10+t,0],[14+t,0],[18+t,0]];
    const a=run(p,echoes,r,t?prior:null);
    assert.deepEqual(a,rerun(p,echoes,r,t?prior:null));
    if(t===0)assert.deepEqual(a,p);
    if(t===10){saved=run.mapPoses();initial=structuredClone(saved);}
    if(t%5===0)assert.equal(run.mapPoses().length,t+1);
  }
  assert.deepEqual(saved,initial);
  assert.deepEqual(run.mapPoses(),rerun.mapPoses());
});

import {receiver as omitReceiver,step as spectralStep,equations as omitEquations,edgesOf,ellipses,select as maskPairs,surface}
  from '../../drf/upper-trained/general/formation/omit.mjs';

test('the upper arc has the specified sum of ranges even for oblique foci',()=>{
  const p=[[21,-2],[27,3]],d=14;
  const [,,,lo,hi,z]=ellipses(p,[[0,1,d]])[0];
  for(let k=lo;k<=hi;k++){
    const length=p.reduce((s,[x,y])=>s+Math.hypot(k-x,z[k]-y),0);
    assert.ok(Math.abs(length-d)<1e-10);
  }
  assert.equal(ellipses(p,[[0,1,4]])[0][5],null);
  const wall=surface();
  for(const t of [1,2,3])wall.add(ellipses(p,[[0,1,t===2?100:d]]),t);
  assert.equal(wall.h[24],z[24]);
});

test('the feedback mask is independent of incident ranges conditional on poses',()=>{
  const p=[[22,0],[24,0],[26,0]],a=omitReceiver(3,'omit'),b=omitReceiver(3,'omit');
  const z=edgesOf(3,[{i:2,j:1,paths:[{dHat:-1},{dHat:25},{dHat:24}]},{i:1,j:3,paths:[{dHat:23}]},
    {i:3,j:2,paths:[{dHat:20}]}]);
  assert.deepEqual(z,[[0,1,24],[0,2,23],[1,2,20]]);
  for(let t=1;t<=6;t++){
    const alt=[[0,1,35],[1,2,20]];
    a.update(p,z,t,ellipses(p,z));b.update(p,alt,t,ellipses(p,alt));
    assert.deepEqual(a.maps[0].h,b.maps[0].h);
    for(const e of [alt,z])for(let i=0;i<3;i++){
      const keep=maskPairs(e,i,t,'omit');
      assert.ok(keep.every(([u,v])=>u!==i&&v!==i));
      const sample=maskPairs(e,i,t,'random');
      assert.equal(new Set(sample).size,keep.length);
      assert.deepEqual(sample,maskPairs(e,i,t,'random'));
    }
    if(t<=3)assert.equal(a.stats().used,0);
  }
  assert.ok(Number.isFinite(a.maps[0].h[25]));
  // Repeated static foci need not yield an interior minimum for a
  // different pair. With a known horizontal section a contact must exist.
  const h=new Float64Array(101).fill(10);
  const [A,B,C,x,y,cnt]=omitEquations(p,0,[[0,1,Math.hypot(2,20)]],{h,spread:new Float64Array(101)});
  assert.equal(cnt,1);
  assert.ok(C>A&&Math.abs(x)+Math.abs(y)<1e-10);
  assert.notDeepEqual(a.maps[2].h,b.maps[2].h);
});

test('directional damping vanishes in a null direction and commutes with rotation',()=>{
  const l=1/.36;
  const [x,y]=spectralStep([0,0,4,0,2]);
  assert.equal(x,0);assert.ok(Math.abs(y-8/(4+l)**2)<1e-12);
  const rotated=spectralStep([2,2,2,Math.SQRT2,Math.SQRT2]);
  for(const r of rotated)assert.ok(Math.abs(r-y/Math.SQRT2)<1e-12);
  assert.ok(Math.abs(spectralStep([0,0,4,0,2],true)[1]-.5*y)<1e-12);
  assert.deepEqual(spectralStep([0,0,0,0,0]),[0,0]);
});
