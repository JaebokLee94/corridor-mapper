import test from 'node:test';
import assert from 'node:assert/strict';
import {createTemporalGatGpr} from '../../drf/temporal-gat.mjs';
import {compactFeatures} from '../../drf/compact-wall.mjs';

test('the temporal GPR retains earlier contacts and extends the sampled domain on an empty frame',()=>{
  const model=createTemporalGatGpr();
  model.predict=()=>[Math.PI/2,.5];
  // Vertical foci 2 m apart and a horizontal ellipse normal give contacts at (2,3), (8,9).
  const link=(i,j,midX,y,radius,heard)=>({i,j,pHat_i:[midX,y-1],pHat_j:[midX,y+1],
    paths:heard?[{dHat:2*Math.hypot(radius,1),sigmaD:.4}]:[]});
  const frame=(t,x,heard)=>({t,configs:[link(1,2,x,3,2,heard),link(3,4,x,9,8,heard)]});
  let result;
  for(let t=1;t<=5;t++)result=model.step(frame(t,0,true));
  const near=(a,b)=>assert(Math.abs(a-b)<1e-10,`${a} differs from ${b}`);
  const check=(result,end)=>{
    const [curve]=result.curves;
    near(curve[0][0],2);near(curve.at(-1)[0],end);
    // The two bins have two contacts each. Solve the centered 2x2 RBF system analytically.
    const diagonal=1+.12/Math.sqrt(2),off=Math.exp(-.5),amplitude=3/(diagonal-off);
    for(const [x,y] of curve)
      near(y,6+amplitude*(Math.exp(-((x-8)**2)/72)-Math.exp(-((x-2)**2)/72)));
  };
  check(result,5);
  check(model.step(frame(6,8,false)),8);
  check(model.estimate(),8);
});

test('CNN window features match direct sums at both boundaries and within overlapping windows',()=>{
  const x=Array.from({length:29},(_,i)=>.2*i),heights=x.map(()=>1);
  const available=[0,3,10,20,28];
  const features=compactFeatures({x,heights,near:heights,prior:heights,
    points:available.map(i=>[x[i],1+i%3,0]),matches:available.map(i=>({x:x[i],g:1,e:2}))});
  for(let i=0;i<x.length;i++){
    const expected=[0,0,0,.25];
    for(const radius of [2,8,20]){
      const indices=available.filter(j=>Math.abs(i-j)<=radius),n=indices.length;
      expected.push(-2*n/(n+.3)||0,Math.log1p(n)/4,indices.reduce((a,j)=>a+j%3,0)/(n+1),Math.log1p(n)/4);
    }
    assert.deepEqual(features[i],expected);
  }
});
