import test from 'node:test';
import assert from 'node:assert/strict';
import {createRecoveryPose} from '../../drf/range-recovery-policy.mjs';

const starts=[[1,2],[8,5],[4,-3]];
const links=[[1,2],[1,3],[2,3]];
function partial(t,direct,shift=[0,0],explicit=false) {
  const moved=starts.map(p=>p.map((v,i)=>v+shift[i]));
  const configs=links.map(([i,j],k)=>({i,j,paths:k===1?[]:[{dHat:20+t*.5+k}]}));
  const wire={t,configs:explicit?configs:configs.filter(c=>c.paths.length)};
  if(direct){
    if(t===1)wire.slamAnchorStart=moved[0];
    wire.slamDirectRanges=links.map(([i,j])=>({i,j,dHat:Math.hypot(...starts[i-1].map((x,k)=>x-starts[j-1][k]))}));
  }else if(t===1)wire.slamKnownStarts=moved;
  return wire;
}
function equalWithin(a,b,epsilon=1e-7){
  assert.equal(a.length,b.length);
  for(let i=0;i<a.length;i++)for(let d=0;d<2;d++)assert.ok(Math.abs(a[i][d]-b[i][d])<epsilon);
}
for(const direct of [false,true]){
  test('range-only learned pose preserves surveyed translations and empty echo records, direct='+direct,()=>{
    const base=createRecoveryPose({vehicles:3,direct}),translated=createRecoveryPose({vehicles:3,direct}),listed=createRecoveryPose({vehicles:3,direct});
    for(let t=1;t<=7;t++){
      const original=base.step(partial(t,direct)),offset=translated.step(partial(t,direct,[21,-17]));
      equalWithin(offset,original.map(([x,y])=>[x+21,y-17]));
      equalWithin(listed.step(partial(t,direct,[0,0],true)),original);
      if(t===1)equalWithin(direct?[original[0]]:original,direct?[starts[0]]:starts);
    }
  });
}
