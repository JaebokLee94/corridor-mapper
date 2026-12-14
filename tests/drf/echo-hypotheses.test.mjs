import test from 'node:test';
import assert from 'node:assert/strict';
import {hypotheses,hypothesisBank} from '../../drf/echo-hypotheses.mjs';

// The plane y=20 reflects the link from (16,0) to (24,0) at (20,20).
// After a 1 m upward step its exact length is hypot(8,38). The winner need
// not be unique: along-wall translations are weakly observable here.
test('hypotheses predict with the prior wall before ingesting the current scan',()=>{
  const p=[[16,0],[24,0],[22,5]];
  const observe=h=>[[0,1,8,Math.hypot(8,2*h)]];
  const a=hypothesisBank(3),b=hypothesisBank(3);
  const initial=a(p,observe(20));
  assert(initial.features.every(x=>Math.abs(x)<1e-12));
  b(p,observe(20));
  const v=a(p,observe(19));
  const z=b(p.map(([x,y])=>[x-20,y+1]),observe(19));
  assert.deepEqual(v,z);
  // The full posterior need not favor +y in this ambiguous single-link case.
  // h=13 is neutral, h=16 increments y. Compare both likelihoods to
  // independently computed mirror-source distances, including posterior odds.
  const loss=Math.log1p(((Math.hypot(8,40)-Math.hypot(8,38))/2)**2);
  assert(Math.abs(v.features[13]-loss)<1e-10);
  assert(Math.abs(v.features[16])<1e-10);
  assert(Math.abs((1+v.features[54+13])/(1+v.features[54+16])-Math.exp(-3*loss))<1e-10);
  let prev=v;
  for(let j=0;j<8;j++){
    const empty=a(p,[]);
    assert(Math.abs(empty.features[54+13]-.72*prev.features[54+13])<1e-10);
    prev=empty;
  }
  assert(a(p,observe(19)).features.slice(0,54).every(x=>x===0));
});

test('feedback preserves the survey, all direct distances, map support and online outputs',()=>{
  const live=hypotheses(3),deferred=hypotheses(3);
  const saved=[],frozen=[];
  for(let t=1;t<=20;t++){
    const x=10+t,p=[[x,0],[x+4,2],[x-2,-1]];
    const pairs=[[0,1],[0,2],[1,2]].map(([i,j])=>{
      const [a,b]=p[i],[c,d]=p[j];
      return [i,j,Math.hypot(a-c,b-d),Math.hypot(a-c,40-b-d)];
    });
    const curves=[[[0,20],[1,20]],[[7,20],[8,20],[9,20]]];
    const out=live.step(p,pairs,t,t%5===0?curves:undefined);
    const sparse=deferred.step(p,pairs,t,t===20?curves:undefined);
    if(t===1)assert.deepEqual(out.poses,p);
    assert.deepEqual(out.poses,sparse.poses);
    if(t===20)assert.deepEqual(out.curves,sparse.curves);
    saved.push(out);frozen.push(structuredClone(out));
    for(const [i,j,d] of pairs){
      const [a,b]=out.poses[i],[c,e]=out.poses[j];
      assert(Math.abs(Math.hypot(a-c,b-e)-d)<1e-10);
    }
    if(t%5===0){
      const xs=lines=>lines.map(line=>line.map(p=>p[0]));
      assert.deepEqual(xs(out.curves),xs(curves));
      assert(out.curves.flat().every(([,y])=>Number.isFinite(y)));
    }
  }
  assert.deepEqual(saved,frozen);
});
