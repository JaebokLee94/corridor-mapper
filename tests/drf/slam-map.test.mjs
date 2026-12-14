import test from 'node:test';
import assert from 'node:assert/strict';
import {slamMapFrame,slamMapBounds} from '../../drf/slam-map.mjs';

test('SLAM display uses the selected prefix for archived and independently arriving results',()=>{
  const reference=[[[1,1],[5,3]],[[2,4],[6,5]],[[3,1],[7,3]]];
  const referenceFrames=reference.map(p=>({p}));
  const scenario={truth:referenceFrames,wire:[{configs:[{i:1,j:2,pHat_i:[9,4],pHat_j:[10,3]}]}]};
  const results=[1,2,3].map(t=>({anchorWorld:[1,1],estimatedPoses:[[t,1],[t+7,-6]],curves:[]}));
  const live=results.map((result,i)=>({t:i+1,result}));
  const saved=results.map((guarded,i)=>({t:i+1,methods:{guarded}}));
  const overlay=slamMapFrame(scenario,2,results[1],live);
  assert.deepEqual(overlay,slamMapFrame(scenario,2,results[1],null,saved));
  const left=results.map(echoSpline=>({methods:{echoSpline,guarded:{}}}));
  assert.deepEqual(overlay,slamMapFrame(scenario,2,results[1],null,left,'echoSpline'));
  assert.deepEqual(overlay.anchor,[1,1]);
  assert.equal(overlay.knownStarts,undefined,'a historical result has only V1 even when truth records every vehicle');
  assert.deepEqual(overlay.reference,reference[1]);
  assert.deepEqual(overlay.referenceTracks,[[[1,1],[2,4]],[[5,3],[6,5]]]);
  assert.deepEqual(overlay.estimated,[[2,1],[9,-6]]);
  assert.deepEqual(overlay.tracks,[[[1,1],[2,1]],[[8,-6],[9,-6]]]);
  assert.deepEqual(slamMapFrame(scenario,1,{},null,[]).anchor,[9,4]);
  assert.equal(slamMapFrame(scenario,0,null,live),null);
});

test('single-anchor range-only trajectory RMSE includes moving V1 and drops future frames when seeking',()=>{
  const scene={truth:[1,2,3].map(()=>({p:[[0,0],[10,0]]})),wire:[]};
  const samples=[0,6,100].map(dx=>({result:{anchorWorld:[0,0],posePopulation:'all',estimatedPoses:[[dx,0],[10,0]]}}));
  const overlay=slamMapFrame(scene,2,samples[1].result,samples);
  assert.equal(overlay.knownStarts,undefined);assert.equal(overlay.trajectoryRmseM,3);
  assert.equal(slamMapFrame(scene,1,samples[0].result,samples).trajectoryRmseM,0);
  assert.equal(slamMapFrame(scene,2,samples[1].result,[{}]).trajectoryRmseM,null);
});

test('SLAM auto-fit includes visible truth, estimates and rendered wall segments',()=>{
  const domain=[0,100,-20,50];
  const overlay={anchor:[0,4],estimated:[[99,4],[163,-48]],reference:[[99,4],[117,13]],curves:[[[30,75],[50,78],[110,120]]]};
  assert.deepEqual(slamMapBounds(domain,domain,overlay,true,true,true),[-10,170,-50,80]);
  assert.deepEqual(slamMapBounds(domain,domain,overlay,false,true,false),[-10,120,-20,50]);
  assert.deepEqual(slamMapBounds(domain,domain,overlay,false,false,false),[-10,110,-20,50]);
  assert.deepEqual(slamMapBounds(domain,domain,overlay,true,false,false,[-18,118]),[-18,170,-50,50]);
  overlay.knownStarts=[[0,4],[-31,12]];
  assert.deepEqual(slamMapBounds(domain,domain,overlay,true,false,false),[-10,170,-50,50],'hidden starts do not expand the viewport');
  overlay.referenceTracks=[[[32,-65],[99,4]]];
  assert.deepEqual(slamMapBounds(domain,domain,overlay,false,true,false),[-10,120,-70,50]);
});
