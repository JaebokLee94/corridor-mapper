import test from 'node:test';
import assert from 'node:assert/strict';
import {JointRangeRecovery} from '../../drf/joint-range-recovery.mjs';
import {PrefixWallMap} from '../../drf/slam-prefix-map.mjs';

const starts=[[-3,0],[2,1],[5,-2]];
const pos=t=>starts.map(([x,y],i)=>[x+.7*(t-1)+.002*(t-1)**2,y+.007*(t-1)**2+i*.0001*(t-1)]);
function frame(t,empty=false){
 const estimated=pos(t),configs=[];
 for(let i=1;i<=3;i++)for(let j=i+1;j<=3;j++){
  const a=estimated[i-1],b=estimated[j-1];
  configs.push({i,j,paths:empty?[]:[{dHat:Math.hypot(a[0]-b[0],60-a[1]-b[1]),sigmaD:.4}],get pHat_i(){throw Error('Post-start pose leakage');}});
 }
 return {t,configs,...(t===1?{slamKnownStarts:structuredClone(starts)}:{})};
}
test('quadratic prefix registration honors the survey and the prior nine positions without rereading the whole history',()=>{
 const history=[],pictures=[];
 const make=est=>({t:0,step(w){const p=structuredClone(est.step(w));this.t=w.t;this.last=p;return {curves:[p]};}});
 const live=new PrefixWallMap(19,make);
 for(let t=1;t<=141;t++){
  const p=pos(t),updated=(t-5)%8===0||t===141||t===1;
  const result=live.step({t},p,updated,[p]);
  if(t>=19&&updated)for(let i=0;i<3;i++)for(let k=0;k<2;k++)assert.ok(Math.abs(result[0][i][k]-p[i][k])<1e-8);
  history.push(result);pictures.push(JSON.stringify(result));
  assert.ok(live.rows.length<=19);
 }
 assert.equal(live.mature.t,132);
 history.forEach((r,i)=>assert.equal(JSON.stringify(r),pictures[i]));
});
test('wall replay preserves original pose and map scheduling, sensor silence, and prior snapshots, even without a configured final T',()=>{
 const options={vehicles:3,mapStride:7,spacing:3,support:5,initializer:'range-rate',mapHead:'soft-em',poseEstimator:{step:w=>pos(w.t)}};
 const plain=new JointRangeRecovery(options),live=new JointRangeRecovery({...options,prefixWindow:19});
 assert.ok(live.prefixMap);assert.equal(live.prefixMap.mature.prefixMap,null);
 const entries=[];let last;
 for(let t=1;t<=117;t++){
  const w=frame(t,t===33||t===40||t===117),before=plain.step(w),after=live.step(w);
  assert.deepEqual(after.estimatedPoses,before.estimatedPoses);
  assert.deepEqual(after.poseEvidence,before.poseEvidence);assert.equal(after.mapUpdated,before.mapUpdated);
  if(t>=19&&!after.mapUpdated)assert.equal(after.curves,last.curves);
  entries.push([after,JSON.stringify(after)]);
  w.configs[0].paths.length=0;
  last=after;
 }
 entries.forEach(([result,snapshot])=>assert.equal(JSON.stringify(result),snapshot));
 const direct=new JointRangeRecovery({...options,direct:true,prefixWindow:19});
 assert.equal(direct.prefixMap,null);
});
