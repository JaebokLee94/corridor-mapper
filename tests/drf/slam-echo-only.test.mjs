import test from 'node:test';
import assert from 'node:assert/strict';
import {EchoOnlySlam,reflectedPath} from '../../drf/slam-echo-only.mjs';

const starts=[[0,0],[3,1],[-2,3],[5,-2],[6,1]],N=starts.length;
const clone=p=>p.map(q=>q.slice());
const dist=(a,b)=>Math.hypot(a[0]-b[0],a[1]-b[1]);
const rmse=(a,b)=>Math.sqrt(a.reduce((s,p,i)=>s+dist(p,b[i])**2,0)/a.length);
function packet(t,poses,visible=true){
  const configs=[];
  for(let i=0;i<N;i++)for(let j=i+1;j<N;j++)
    configs.push({i:i+1,j:j+1,paths:visible?[{dHat:dist([poses[i][0],20-poses[i][1]],poses[j]),sigmaD:.12}]:[]});
  return {t,configs,...(t===1?{slamKnownStarts:clone(starts)}:{})};
}

test('finite planar image path and both endpoint gradients agree with independent mirror geometry',()=>{
  const a=[-2,1],b=[3,3],n=[-.6,.8],c=9,wall={n,c,lo:-40,hi:40};
  const reflected=p=>p.map((v,k)=>v+2*(c-n[0]*p[0]-n[1]*p[1])*n[k]);
  const expected=(p,q)=>dist(reflected(p),q),hit=reflectedPath(a,b,wall);
  assert.ok(Math.abs(hit.length-expected(a,b))<1e-12);
  for(let e=0;e<2;e++)for(let axis=0;axis<2;axis++){
    const args=clone([a,b]),eps=1e-5;
    args[e][axis]+=eps;const hi=expected(...args);
    args[e][axis]-=2*eps;const lo=expected(...args);
    assert.ok(Math.abs((hi-lo)/(2*eps)-[hit.ga,hit.gb][e][axis])<1e-8);
  }
  assert.equal(reflectedPath(a,b,{...wall,lo:hit.contact+1}),null);
});

test('reflected lengths move positions off a fixed proposal on a surveyed planar test; empty links freeze them',()=>{
  const model=new EchoOnlySlam({vehicles:N,sigmaD:.12,posePredictor:s=>({step:()=>s})});
  const initial=model.step(packet(1,starts));
  assert.deepEqual(initial.estimatedPoses,starts);
  assert.ok(initial.curves.length>0);
  const truth=starts.map(([x,y],i)=>[x,y+.15*(i+1)]),next=model.step(packet(2,truth));
  assert.ok(next.poseEvidence.matchedEchoes>=N);
  assert.ok(next.poseEvidence.conditionalRank<2*N,'common translation parallel to a single plane is unobservable');
  assert.ok(rmse(next.estimatedPoses,truth)<rmse(starts,truth)*.5,JSON.stringify(next));
  const silent=model.step(packet(3,truth,false));
  assert.deepEqual(silent.estimatedPoses,next.estimatedPoses);
  assert.equal(silent.poseEvidence.priorOnly,true);
});

test('echo-only packets are unordered within each pair and never read pose, noise position, route or direct range fields',()=>{
  const model=new EchoOnlySlam({vehicles:N}),second=new EchoOnlySlam({vehicles:N});
  for(let t=1;t<=8;t++){
    const w=packet(t,starts),mirrored=structuredClone(w);
    for(const c of w.configs){
      c.paths.push({dHat:45+2*c.j});Object.defineProperty(c,'pHat_i',{get(){throw Error('forbidden position');}});
    }
    Object.defineProperty(w,'slamDirectRanges',{get(){throw Error('forbidden direct range');}});
    for(const c of mirrored.configs){
      c.paths.unshift({dHat:45+2*c.j});[c.i,c.j]=[c.j,c.i];
    }
    mirrored.configs.reverse();
    assert.deepEqual(model.step(w),second.step(mirrored));
  }
});

test('range wrapper corrections enter the next prediction and the positions used by map fitting',()=>{
  const model=new EchoOnlySlam({vehicles:N});
  model.step(packet(1,starts));
  const forced=starts.map(([x,y])=>[x+.7,y+.3]);
  const output=model.step(packet(2,starts,false),()=>forced);
  assert.deepEqual(output.estimatedPoses,forced);
  const row=model.spline.pairs.get('1,2').frames.at(-1);
  assert.deepEqual(row.a,forced[0]);assert.deepEqual(row.b,forced[1]);
  assert.deepEqual(model.step(packet(3,starts,false)).estimatedPoses,forced);
});

test('motion memory scales the last signed displacement without a forward bias',()=>{
  const moved=starts.map(([x,y])=>[x-2,y+1]);
  for(const memory of [undefined,0,.75,1]){
    const model=new EchoOnlySlam({vehicles:N,poseSteps:0,motionMemory:memory,upperGauge:true});
    model.step(packet(1,starts));
    model.step(packet(2,moved),()=>moved);
    const next=model.step(packet(3,moved)).estimatedPoses;
    assert.deepEqual(next,moved.map(([x,y])=>[x-2*(memory??.75),y+(memory??.75)]));
    assert.equal(model.spline.side,'upper');
  }
  for(const motionMemory of [-1,NaN,1.1,'0'])assert.throws(()=>new EchoOnlySlam({vehicles:N,motionMemory}),/memory/);
});

test('duplicate and late surveys, invalid paths and out-of-order packets cannot replace the last causal state',()=>{
  const model=new EchoOnlySlam({vehicles:N}),w=packet(1,starts);
  assert.throws(()=>model.step({...w,slamKnownStarts:starts.slice(1)}),/survey/);
  const invalid=structuredClone(w);invalid.configs[0].paths[0].sigmaD=NaN;
  assert.throws(()=>model.step(invalid),/echo pair/);
  assert.throws(()=>model.step({...w,configs:[null]}),/echo pair/);
  assert.throws(()=>model.step({...w,configs:Array(2)}),/echo pair/);
  model.step(w);
  assert.throws(()=>model.step({...packet(2,starts),slamKnownStarts:starts}),/survey/);
  assert.throws(()=>model.step(packet(3,starts)),/consecutive/);
  assert.doesNotThrow(()=>model.step(packet(2,starts)));
});

test('local mapping retains both independently measured planar reflectors and a finite survey support',()=>{
  const model=new EchoOnlySlam({vehicles:N,sigmaD:.12,mapMode:'local'}),wire=packet(1,starts);
  for(const c of wire.configs){
    const a=starts[c.i-1],b=starts[c.j-1];
    c.paths.push({dHat:dist([a[0],-16-a[1]],b),sigmaD:.12});
  }
  const output=model.step(wire);
  for(const y of [-8,10]){
    const near=output.curves.find(line=>line.length===2&&line.every(p=>Math.abs(p[1]-y)<.04));
    assert.ok(near,'Both walls have separate multi-pair echo support');
    assert.ok(near.every(p=>p[0]>=-2.01&&p[0]<=6.01),'Actual specular contacts bound the mapped portion');
  }
});

test('multiple local patches at one time cannot corroborate one another beyond surveyed wall support',async()=>{
  const {EchoTangentMap}=await import('../../drf/echo-tangent-map.mjs');
  const map=new EchoTangentMap(),plane=x=>({n:[0,1],c:10,lo:x,hi:x+2});
  map.observe([plane(0)],true);
  map.observe([plane(5),plane(5)]);
  assert.equal(map.curves(.4).length,1);
  map.observe([plane(5)]);
  const segments=map.curves(.4);
  assert.deepEqual(segments.map(s=>[s[0],s.at(-1)]),[[[0,10],[2,10]],[[5,10],[7,10]]]);
});
