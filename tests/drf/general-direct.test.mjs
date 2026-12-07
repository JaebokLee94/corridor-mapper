import test from 'node:test';
import assert from 'node:assert/strict';
import {createRecovery} from '../../drf/upper-trained/general/direct/upper-direct.mjs';
import {fixture} from './fixtures/upper-trained-packets.mjs';

function packet(vehicles,t,reorder=false) {
  const p=fixture(vehicles,true,t);
  delete p.slamAnchorHeadingRad;
  for(const name of ['slamKnownStarts','slamAnchorHeadingRad','truth','velocity','odometry'])
    Object.defineProperty(p,name,{get(){throw Error('unavailable '+name);}});
  if(reorder)for(const rows of [p.configs,p.slamDirectRanges]){
    rows.reverse();
    for(const row of rows)[row.i,row.j]=[row.j,row.i];
  }
  return p;
}
for(const vehicles of [3,10])test('causal no-heading Direct, '+vehicles+' vehicles',()=>{
  const a=createRecovery({vehicles,finalT:10}),b=createRecovery({vehicles,finalT:6});
  let prev,first;
  for(let t=1;t<=10;t++){
    const wire=packet(vehicles,t),v=a.step(wire);
    if(t===1){assert.deepEqual(v.estimatedPoses[0],wire.slamAnchorStart);first=v.estimatedPoses;}
    for(let i=0;i<vehicles;i++){
      assert(v.estimatedPoses[i].every(Number.isFinite));
      if(prev)assert(v.estimatedPoses[i][0]>prev[i][0]);
    }
    // Stopping the replay earlier may publish a final map, but cannot move an already reported pose.
    if(t<=6)assert.deepEqual(b.step(packet(vehicles,t,true)).estimatedPoses,v.estimatedPoses);
    prev=v.estimatedPoses;
  }
  assert.deepEqual(first[0],packet(vehicles,1).slamAnchorStart);
});
test('empty reflection history yields no estimated wall',()=>{
  const r=createRecovery({vehicles:3,finalT:6});
  for(let t=1;t<=6;t++){
    const p=packet(3,t);
    for(const c of p.configs)c.paths=[];
    assert.deepEqual(r.step(p).curves,[]);
  }
});
