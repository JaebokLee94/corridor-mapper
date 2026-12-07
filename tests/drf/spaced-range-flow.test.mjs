import test from 'node:test';
import assert from 'node:assert/strict';
import {RangeFlow} from '../../drf/upper-trained/general/spaced-straight/range-flow.mjs';

// Reflection across n·p=h gives r_ij²=|p_i-p_j|²+4(h-n·p_i)(h-n·p_j).
test('a translating formation measures the expected normal component of travel',()=>{
  const starts=[[0,1],[2,-1],[3,2]],slope=.4,ny=1/Math.hypot(1,slope),nx=slope*ny;
  const sensor=new RangeFlow(starts),slot=sensor.slopes.indexOf(slope);
  assert.notEqual(slot,-1);
  for(let t=0;t<4;t++){
    const shifted=starts.map(([x,y])=>[x+.85*t,y]);
    const d=shifted.map(([x,y])=>20-nx*x-ny*y),ranges=[];
    for(let i=0;i<3;i++)for(let j=i+1;j<3;j++){
      const dx=shifted[i][0]-shifted[j][0],dy=shifted[i][1]-shifted[j][1];
      ranges.push(Math.sqrt(dx*dx+dy*dy+4*d[i]*d[j]));
    }
    const features=sensor.step(ranges,t),offset=3+5*slot;
    assert.ok(Math.abs(features[offset])<1e-11);
    if(t>=2)assert.ok(Math.abs(features[offset+2]+.85*nx)<1e-11);
  }
});
