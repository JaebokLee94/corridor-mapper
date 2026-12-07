import assert from 'node:assert/strict';
import test from 'node:test';
import {createRecovery} from '../../drf/upper-trained/general/layered/receiver.mjs';
const starts=n=>Array.from({length:n},(_,i)=>[3+1.7*i,9+(i%3)*1.4]);
function wire(t,n,select=()=>true){
 const p=starts(n),configs=[],slamDirectRanges=[];
 for(let i=0;i<n;i++)for(let j=i+1;j<n;j++){
  configs.push({i:i+1,j:j+1,paths:[]});
  const d=Math.hypot(p[i][0]-p[j][0],p[i][1]-p[j][1]);
  if(select(i,j))slamDirectRanges.push({i:i+1,j:j+1,dHat:i===0&&j===1?-.05:d});
 }
 return {t,configs,slamDirectRanges,...(t===1?{slamAnchorStart:p[0]}:{})};
}
test('a finite negative link and one missing link do not drop an otherwise constrained ten-vehicle formation',()=>{
 const m=createRecovery({mode:'spline-slam-range',wallMode:'both',vehicles:10,finalT:4});
 const q=m.step(wire(1,10,(i,j)=>!(i===0&&j===2))).estimatedPoses;
 assert.deepEqual(q[0],starts(10)[0]);assert.ok(q.every(p=>p?.every(Number.isFinite)));
 const next=m.step(wire(2,10,()=>false)).estimatedPoses;assert.ok(next.every((p,i)=>p[0]>q[i][0]));
});
test('V1 is continuous while an incomplete triangle waits for range registration',()=>{
 const m=createRecovery({mode:'spline-slam-range',wallMode:'upper',vehicles:3,finalT:4});
 const first=m.step(wire(1,3,(i,j)=>i!==1)).estimatedPoses;assert.deepEqual(first,[starts(3)[0],null,null]);
 const pending=m.step(wire(2,3,(i,j)=>i!==1)).estimatedPoses;assert.ok(pending[0][0]>first[0][0]);assert.equal(pending[1],null);
 const next=m.step(wire(3,3)).estimatedPoses;assert.ok(next[0][0]>pending[0][0]);assert.ok(next.every(p=>p?.every(Number.isFinite)));
});
test('surveyed straight motion keeps initial lane heights and excludes direct measurements',()=>{
 const mk=()=>createRecovery({mode:'spline-slam',wallMode:'straight',vehicles:3,finalT:4}),a=mk(),b=mk();
 const p=starts(3);let last;
 for(let t=1;t<=4;t++){
  const w=wire(t,3),input={t,configs:w.configs,...(t===1?{slamKnownStarts:p}:{})};
  const q=a.step(input).estimatedPoses;
  assert.deepEqual(q,b.step({...input,slamDirectRanges:w.slamDirectRanges.map(z=>({...z,dHat:1e8}))}).estimatedPoses);
  q.forEach((v,i)=>{assert.equal(v[1],p[i][1]);if(last)assert.ok(v[0]>last[i][0]);});last=q;
 }
});
