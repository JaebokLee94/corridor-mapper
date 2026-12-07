import test from 'node:test';
import assert from 'node:assert/strict';
import {createRecovery} from '../../drf/upper-trained/general/upper-v3-echo/receiver.mjs';

test('upper No Direct keeps the survey and cannot build a wall without echoes',()=>{
 const opts={vehicles:3,mode:'spline-slam',wallMode:'random',finalT:6};
 const receiver=createRecovery(opts),starts=[[.3,4],[1.8,1],[4.8,9]];
 let prev;
 for(let t=1;t<=6;t++){
  const packet={t,...(t===1?{slamKnownStarts:starts}:{}),configs:[[1,2],[1,3],[2,3]].map(([i,j])=>({i,j,paths:[]}))};
  for(const forbidden of ['slamDirectRanges','slamAnchorHeadingRad','odometry','truth']){
   Object.defineProperty(packet,forbidden,{get(){throw Error('Unexpected sensor access');}});
  }
  const current=receiver.step(packet);
  if(t===1)assert.deepEqual(current.estimatedPoses,starts);
  else for(let i=0;i<3;i++)assert.ok(current.estimatedPoses[i][0]>prev[i][0]);
  assert.ok(current.estimatedPoses.flat().every(Number.isFinite));
  assert.deepEqual(current.curves,[]);
  prev=current.estimatedPoses;
 }
});
