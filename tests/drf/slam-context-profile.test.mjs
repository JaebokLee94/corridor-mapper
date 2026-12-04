import test from 'node:test';
import assert from 'node:assert/strict';
import {ProfileMap} from '../../drf/range-recovery/profile-map.mjs';
import weights from '../../drf/range-recovery/profile-weights.mjs';

test('a direct profile uses the current pose context only on sampled echo frames below half nominal weight',()=>{
 const poses=[[0,0],[3,1],[5,-1]],configs=[{i:1,j:2,paths:[{dHat:18}]}],hidden=poses.map(()=>[0]);
 const vertical=Array(130).fill(0);vertical[64]=.45;vertical[129]=.55;
 const probability=Array.from({length:25},()=>[vertical,vertical]);
 const selected=[];
 const profile=new ProfileMap(weights(),poses[0],3,(p,h)=>{
  assert.equal(p,poses);assert.equal(h,hidden);selected.push(true);
  return {center:[0,0],prob:probability};
 });
 const fitted=[[[1,1],[2,2],[3,3]]];
 function threshold(){
  let used;
  const original=profile.profiles;
  profile.profiles=(a,b)=>{used=[a,b];return [];};
  assert.deepEqual(profile.curves(fitted),fitted);
  profile.profiles=original;
  return used;
 }
 profile.observe(1,poses,configs,{weight:.1,hidden});
 assert.deepEqual(threshold(),[.35,.3]);
 profile.observe(2,poses,configs,{weight:.1,hidden});
 profile.observe(4,poses,configs,{weight:.5,hidden});
 assert.deepEqual(threshold(),[.6,.6]);
 profile.observe(7,poses,[{i:1,j:2,paths:[]}],{weight:.1,hidden});
 profile.observe(10,poses,configs);
 assert.equal(selected.length,1);
 assert.equal(profile.totalSamples,3);
 assert.equal(profile.contextSamples,1);
});
