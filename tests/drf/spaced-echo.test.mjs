import test from 'node:test';
import assert from 'node:assert/strict';
import {createRecovery} from '../../drf/upper-trained/general/spaced-echo/receiver.mjs';

test('spaced No Direct consumes one survey and emits forward poses through silent frames',()=>{
 for(const wallMode of ['upper','random'])for(const vehicles of [3,10]){
  const receiver=createRecovery({vehicles,mode:'spline-slam',wallMode,finalT:5});
  const starts=Array.from({length:vehicles},(_,i)=>[(i*7)%11,(i*11)%17-8]);
  const configs=starts.flatMap((_,i)=>starts.slice(i+1).map((_,j)=>({i:i+1,j:i+j+2,paths:[]})));
  let previous;
  for(let t=1;t<=5;t++){
   const packet={t,configs,...(t===1?{slamKnownStarts:starts}:{})};
   for(const key of [...(t>1?['slamKnownStarts']:[]),'slamDirectRanges','slamAnchorHeadingRad','odometry','truth']){
    Object.defineProperty(packet,key,{get(){throw Error('Unexpected sensor access');}});
   }
   const current=receiver.step(packet);
   if(t===1)assert.deepEqual(current.estimatedPoses,starts);
   else current.estimatedPoses.forEach(([x,y],i)=>assert.ok(Number.isFinite(y)&&x>previous[i][0]));
   assert.deepEqual(current.curves,[]);
   previous=current.estimatedPoses;
  }
 }
});
