import test from 'node:test';
import assert from 'node:assert/strict';
import {echoRegister} from '../../drf/echo-register.mjs';

test('rolling registration preserves online poses and counts each expired scan once',()=>{
  const live=echoRegister(3,true),sparse=echoRegister(3,true),isolated=echoRegister(3,true);
  const legacy=echoRegister(3);
  const context=new Float64Array(64),wall=Array(101).fill(20);
  const prior={wall,curves:[wall.map((y,x)=>[x,y])]};
  const area=([[x,y],[u,v],[a,b]])=>(u-x)*(b-y)-(v-y)*(a-x);
  const emitted=[],saved=[];
  let firstMap;
  for(let t=1;t<=24;t++){
    const x=6+t,y=Math.sin(t/5),fleet=[[x,y],[x+7,-3],[x+12,2-y]];
    // Distances in metres. Mirror the second endpoint across the plane y=20.
    const pairs=[[0,1],[0,2],[1,2]].map(([i,j])=>{
      const [a,b]=fleet[i],[c,d]=fleet[j];
      return [i,j,Math.hypot(a-c,b-d),Math.hypot(a-c,40-b-d)];
    });
    legacy.step(fleet,pairs,context,t);
    const current=live.step(fleet,pairs,context,t);
    if(t===1)assert.deepEqual(current,fleet);
    assert.deepEqual(current,sparse.step(fleet,pairs,context,t));
    emitted.push(current);
    saved.push(structuredClone(current));
    // A proper rigid transform preserves signed area and all distances up to roundoff.
    assert(Math.abs(area(current)-area(fleet))<1e-10);
    for(const [i,j,d] of pairs){
      const [a,b]=current[i],[c,e]=current[j];
      assert(Math.abs(Math.hypot(a-c,b-e)-d)<1e-10);
    }
    if(t%5===0||t===16||t===17||t===24){
      const map=live.curves(prior);
      assert.equal(map[0].length,wall.length);
      assert(map[0].every(([,h])=>Number.isFinite(h)));
      assert.deepEqual(live.curves(prior),map);
      if(t===17||t===24)assert.deepEqual(sparse.curves(prior),map);
    }
    // With one fixed survey scan and no later returns, eviction at t=17
    // must preserve the same evidence, neither dropping nor duplicating it.
    isolated.step(fleet,t===1?pairs:pairs.map(p=>p.slice(0,3)),context,t);
    if(t===1)firstMap=isolated.curves(prior);
    if(t===17)assert.deepEqual(isolated.curves(prior),firstMap);
  }
  assert.deepEqual(emitted,saved);
  assert.notDeepEqual(live.curves(prior),legacy.curves(prior),'window mode must use the new receiver');
});
