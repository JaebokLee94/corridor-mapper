import assert from 'node:assert/strict';
import test from 'node:test';
import {createUpperTrained} from '../../drf/upper-trained/index.mjs';
import {createEchoFrameReader, readReflections} from '../../drf/upper-trained/general/independent-echo/fusion.mjs';
import {EchoFeatures} from '../../drf/upper-trained/general/spaced-echo/formation/features.mjs';
import {fixture} from './fixtures/upper-trained-packets.mjs';

test('one echo frame per packet preserves history, input order and independent receiver runs', () => {
  const streams = [0, 8].map(delta => ({delta, shared:createEchoFrameReader(3)}));
  for (let t=1;t<=22;t++) for (const stream of streams) {
    const wire = fixture(3,false,t);
    wire.configs.reverse();
    for (const pair of wire.configs) {
      [pair.i,pair.j] = [pair.j,pair.i];
      if (t % 3 === 0) pair.paths = [];
      else pair.paths = pair.paths.concat({dHat:34 + stream.delta + pair.i});
    }
    if (t === 1) stream.reference = new EchoFeatures(wire.slamKnownStarts);
    const expected = stream.reference.step(readReflections(wire,3));
    const got = stream.shared(wire);
    assert.deepEqual(got,expected);
    assert.equal(stream.shared(wire),got);
  }
});

test('the three ten-car No Direct refinements extract the packet just once', async t => {
  const model = await createUpperTrained({vehicles:10,direct:false,wallMode:'upper',general:true,
    spaced:true,closeFleet:true,independentMotionFit:true,temporalRangeFit:true,finalT:2});
  const calculate = t.mock.method(EchoFeatures.prototype,'step');
  for (let tick=1;tick<=2;tick++) {
    const result=model.step(fixture(10,false,tick));
    assert.equal(calculate.mock.callCount(),tick);
    assert.equal(result.estimatedPoses.length,10);
  }
});

test('Direct uses unordered triangles with the same lower median and fresh-echo fallback', async () => {
  const {createDirectRefinement} = await import('../../drf/upper-trained/general/temporal-direct/index.mjs');
  for (const n of [3,10]) {
    const model = createDirectRefinement({vehicles:n,route:'upper'});
    const xy = Array.from({length:n}, (_,i)=>[i, 0]);
    for (let tick=1;tick<=3;tick++) {
      const wire=fixture(n,true,tick);
      // Full graph, a sparse graph with no triangle, then a frame with no new echo.
      wire.configs.forEach((c,k)=>{ if (tick===3 || tick===2 && k>=2) c.paths=[]; });
      const heights=xy.map(()=>Array(n).fill(0));
      for (const [k,c] of wire.configs.entries()) if (c.paths.length) {
        const height=.5*Math.sqrt(Math.max(0,c.paths[0].dHat**2-wire.slamDirectRanges[k].dHat**2));
        heights[c.i-1][c.j-1]=heights[c.j-1][c.i-1]=height;
      }
      const signature=model.observer.signatures.step.bind(model.observer.signatures);
      let current;
      model.observer.signatures.step=(...args)=>(current=signature(...args));
      model.step(wire,xy);
      model.observer.signatures.step=signature;
      for (let i=0;i<n;i++) {
        const values=[];
        for (let j=0;j<n;j++) for (let k=0;k<n;k++)
          if (heights[i][j]>.12 && heights[i][k]>.12 && heights[j][k]>.12)
            values.push(Math.min(80,heights[i][j]*heights[i][k]/heights[j][k]));
        const expected=values.length?values.sort((a,b)=>a-b)[(values.length-1)>>1]:
          heights[i].reduce((sum,h)=>sum+h,0)/Math.max(1,heights[i].filter(h=>h>.12).length);
        assert.equal(current(i,(i+1)%n)[0],expected/28);
      }
    }
  }
});
