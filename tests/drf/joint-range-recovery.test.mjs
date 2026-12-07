import test from 'node:test';
import assert from 'node:assert/strict';
for(const direct of [false,true])test(`positive causal advances are the focus coordinates recorded by the map (direct=${direct})`,()=>{
 const e=new JointRangeRecovery({vehicles:3,direct,forwardOnly:true,finalT:7,poseEstimator:{
   step(w){return start.map(([x,y])=>[x-4*w.t,y+.2*w.t]);}
 }});
 let prev;
 for(let t=1;t<=7;t++){
   const w=packet(t,direct,t===4);
   Object.defineProperty(w,'slamAnchorHeadingRad',{get(){throw Error('undeclared heading read');}});
   const out=e.step(w);
   if(t===1)assert.deepEqual(direct?out.estimatedPoses[0]:out.estimatedPoses,direct?start[0]:start);
   if(prev)assert.ok(out.estimatedPoses.every(([x],i)=>x>prev[i][0]));
   assert.deepEqual(e.base.poses,out.estimatedPoses);
   const frames=e.base.spline.pairs.get('1,2').frames;
   assert.deepEqual(frames.at(-1).a,out.estimatedPoses[0]);
   assert.deepEqual(frames.at(-1).b,out.estimatedPoses[1]);
   prev=copy(out.estimatedPoses);
 }
});

test('disconnected forward Direct advances only the prior for the surveyed V1 and preserves later relative geometry',()=>{
 const e=new JointRangeRecovery({vehicles:3,direct:true,forwardOnly:true,poseEstimator:{step(){throw Error('invalid survey');}}});
 const w=packet(1,true);w.slamDirectRanges=[];
 const a=e.step(w),b=e.step(packet(2,true));
 assert.deepEqual(a.estimatedPoses,[start[0]]);
 assert.equal(b.estimatedPoses.length,1);assert.ok(b.estimatedPoses[0][0]>start[0][0]);
 assert.equal(b.relativePoses.length,3);assert.equal(b.curves.length,0);
 assert.equal(b.poseEvidence.worldFrameRegistered,false);
});
import {JointRangeRecovery,createRecoveryFactory} from '../../drf/joint-range-recovery.mjs';
const start=[[3,-1],[6,1],[0,2]],pair=[[1,2],[1,3],[2,3]],copy=x=>structuredClone(x);
function packet(t,direct=false,empty=false){
 const configs=pair.map(([i,j])=>{const a=start[i-1],b=start[j-1];return {i,j,paths:empty?[]:[{dHat:Math.hypot(a[0]-b[0],25-a[1]-b[1]),sigmaD:.4}],get pHat_i(){throw Error('pose leak');}};});
 const w={t,configs,get moves(){throw Error('motion leak');}};
 if(direct){if(t===1)w.slamAnchorStart=start[0].slice();Object.defineProperty(w,'slamKnownStarts',{get(){throw Error('fleet survey leak')}});
 w.slamDirectRanges=empty?[]:pair.map(([i,j])=>({i,j,dHat:Math.hypot(start[i-1][0]-start[j-1][0],start[i-1][1]-start[j-1][1]),sigmaD:.4}));}
 else {if(t===1)w.slamKnownStarts=copy(start);Object.defineProperty(w,'slamDirectRanges',{get(){throw Error('direct leak')}});}
 return w;
}
function spy(direct,records=[]){return {step(w){records.push(Object.keys(w).sort());for(const c of w.configs)assert.deepEqual(Object.keys(c).sort(),['i','j','paths']);
 assert.equal('moves' in w,false);assert.equal('slamDirectRanges' in w,direct);assert.equal('slamKnownStarts' in w,!direct&&w.t===1);assert.equal('slamAnchorStart' in w,direct&&w.t===1);
 return start.map(p=>[p[0]+w.t*.3,p[1]+.02*Math.sin(w.t)]);}};}
for(const direct of [false,true])for(const mapHead of ['base','soft','em','soft-em'])test(`authorized receiver only, no sensor hold; ${direct} ${mapHead}`,()=>{
 const calls=[],e=new JointRangeRecovery({vehicles:3,direct,mapHead,finalT:15,poseEstimator:spy(direct,calls)});
 const first=e.step(packet(1,direct)),initial=copy(first.estimatedPoses);assert.deepEqual(first.anchorWorld,start[0]);assert.deepEqual(direct?first.estimatedPoses[0]:first.estimatedPoses,direct?start[0]:start);assert.equal('knownStartsWorld' in first,!direct);
 let prev=first;for(let i=2;i<=12;i++)prev=e.step(packet(i,direct));const before=copy(prev.estimatedPoses);
 for(let i=13;i<=15;i++){const silent=e.step(packet(i,direct,true));assert.deepEqual(silent.estimatedPoses,before);assert.equal(silent.mapUpdated,false);assert.equal(silent.curves,prev.curves);assert.equal(silent.poseEvidence.priorOnly,true);}
 assert.equal(calls.length,15);assert.deepEqual(first.estimatedPoses,initial);
});
test('partial registration falls back to direct relative-only/recovered-world behavior without calling new pose model',()=>{
 for(const edgeCount of [0,1,2]){const e=new JointRangeRecovery({vehicles:3,direct:true,mapHead:'soft-em',poseEstimator:{step(){throw Error('unexpected learned pose');}}});const first=packet(1,true);first.slamDirectRanges=first.slamDirectRanges.slice(0,edgeCount);const a=e.step(first),b=e.step(packet(2,true));assert.equal('knownStartsWorld' in a,false);
 if(edgeCount<2){assert.deepEqual(a.estimatedPoses,[start[0]]);assert.deepEqual(b.estimatedPoses,[]);assert.equal(b.poseEvidence.worldFrameRegistered,false);assert.deepEqual(b.relativePoses[0],[0,0]);}
 else {assert.equal(a.estimatedPoses.length,3);assert.equal(b.estimatedPoses.length,3);assert.equal(b.ambiguous,true);}}
});
test('custom knot, support, kernel, map stride, zero pose iterations, factory',async()=>{
 const kernel=()=>{throw Error('diagnostic sentinel kernel called')};const callback=await createRecoveryFactory(o=>spy(o.direct),{mapHead:'soft-em',poseSteps:0,spacing:3.5,support:5.5,mapStride:3,stationaryCandidates:kernel})({vehicles:3,sigmaD:.4,finalT:16,mode:'spline-slam'});
 assert.equal(callback.bundle,null);assert.equal(callback.paired.step,3.5);assert.equal(callback.base.spline.grid.stationaryCandidates,kernel);assert.equal(callback.base.spline.grid.spacing,3.5);assert.equal(callback.base.spline.fixedSupport,5.5);
 const est=new JointRangeRecovery({vehicles:3,mapStride:3,poseSteps:1,spacing:3.5,mapHead:'soft',finalT:16,poseEstimator:spy(false)});
 assert.equal(est.bundle.options.iterations,1);assert.equal(est.bundle.options.segmentSpacing,2.625);
 const due=[];for(let i=1;i<=16;i++)if(est.step(packet(i)).mapUpdated)due.push(i);assert.deepEqual(due,[1,5,8,11,14,16]);
});
test('validation before updating a stateful pose model allows retrying malformed ranges or echo paths',()=>{
 const calls=[],e=new JointRangeRecovery({vehicles:3,direct:true,poseEstimator:spy(true,calls)});const bad=packet(1,true);bad.slamDirectRanges.push(bad.slamDirectRanges[0]);assert.throws(()=>e.step(bad),/repeated/);assert.equal(calls.length,0);e.step(packet(1,true));const echo=packet(2,true);echo.configs[0].paths[0].dHat=NaN;assert.throws(()=>e.step(echo),/Invalid/);assert.equal(calls.length,1);e.step(packet(2,true));assert.equal(calls.length,2);
});
test('pose and report updates canonicalize pair IDs, permuted pair arrays and unordered multipath lengths',()=>{
 for(const direct of [false,true]){const shots=[];
  for(const flip of [false,true]){const seen=[];const est=new JointRangeRecovery({vehicles:3,direct,
    poseEstimator:{step(w){seen.push(copy(w));return start;}},
    reportRefinement:{step(w,out){assert.deepEqual(w,seen.at(-1));return out;}}});
   for(let t=1;t<=2;t++){const w=packet(t,direct);for(const c of w.configs){c.paths.push({dHat:3+.1*c.i,sigmaD:.8});if(flip){[c.i,c.j]=[c.j,c.i];c.paths.reverse();}}if(flip){w.configs.reverse();if(direct){w.slamDirectRanges.reverse();for(const r of w.slamDirectRanges)[r.i,r.j]=[r.j,r.i];}}est.step(w);}
   shots.push(seen);}
  assert.deepEqual(shots[0],shots[1]);}
});
test('a complete noisy range graph retains its learned pose when one short measured edge crosses zero',()=>{
 const calls=[],est=new JointRangeRecovery({vehicles:3,direct:true,poseEstimator:spy(true,calls)}),w=packet(1,true);
 w.slamDirectRanges[0].dHat=-.06;const frame=est.step(w);
 assert.equal(calls.length,1);assert.equal(frame.poseEvidence.directRangeCount,3);assert.equal(frame.poseEvidence.worldFrameRegistered,true);assert.deepEqual(frame.estimatedPoses[0],start[0]);
});
test('ten-car complete capture with one negative reading remains registered; disconnected positive subgraphs wait',()=>{
 const n=10,anchor=[2,1],survey=Array.from({length:n},(_,i)=>[2+i,1]);
 for(const condition of ['one-negative','disconnected','all-nonpositive']){
  let calls=0;const estimator=new JointRangeRecovery({vehicles:n,direct:true,poseEstimator:{step(){calls++;return survey;}}});
  const configs=[],ranges=[];for(let i=1;i<=n;i++)for(let j=i+1;j<=n;j++){
   configs.push({i,j,paths:[]});let value=j-i;
   if(condition==='one-negative'&&i===1&&j===2||condition==='disconnected'&&i<=5&&j>5||condition==='all-nonpositive')value=(i+j)%2?-.045:0;
   ranges.push({i,j,dHat:value,sigmaD:.4});}
  const a=estimator.step({t:1,configs,slamDirectRanges:ranges,slamAnchorStart:anchor});assert.equal(calls,condition==='one-negative'?1:0);
  if(condition==='one-negative'){assert.equal(a.estimatedPoses.length,n);assert.equal(a.poseEvidence.directRangeCount,45);}
  else{assert.deepEqual(a.estimatedPoses,[anchor]);assert.equal(a.poseEvidence.worldFrameRegistered,false);
   const later=estimator.step({t:2,configs,slamDirectRanges:ranges.map(r=>({...r,dHat:r.j-r.i}))});
   assert.deepEqual(later.estimatedPoses,[]);assert.equal(later.relativePoses.length,n);assert.deepEqual(later.relativePoses[0],[0,0]);}
 }
});

test('Direct profile samples final poses and advances its readout only on a wall update with echoes',()=>{
  const events=[],observed=new Map(),sampled=[],reads=[];
  const profileFactory=anchor=>{
    assert.deepEqual(anchor,start[0]);
    events.push(['anchor',1]);
    return {
      observe(t,poses){
        events.push(['observe',t]);
        observed.set(t,copy(poses));
        if ((t-1)%3===0) sampled.push(t);
      },
      curves(base){
        const t=events.at(-1)[1];
        assert.deepEqual(events.at(-1),['observe',t]);
        reads.push(t);
        return [...base,[[101,t],[102,t],[103,t]]];
      },
    };
  };
  const estimator=new JointRangeRecovery({vehicles:3,direct:true,mapHead:'soft-em',poseSteps:1,
    finalT:12,mapStride:3,poseEstimator:spy(true),profileFactory});
  let last;
  for(let t=1;t<=12;t++){
    const wire=packet(t,true,t===11);
    if(t===8)for(const row of wire.configs)row.paths=[];
    const frame=estimator.step(wire);
    if(t===8||t===11){
      assert.equal(observed.has(t),false);
      assert.equal(frame.mapUpdated,false);
    }else assert.deepEqual(observed.get(t),frame.estimatedPoses);
    if(frame.mapUpdated)assert.deepEqual(frame.curves.at(-1),[[101,t],[102,t],[103,t]]);
    else assert.equal(frame.curves,last.curves);
    assert.equal(frame.poseEvidence.supplementalProfile,true);
    assert.equal('knownStartsWorld' in frame,false);
    last=frame;
  }
  assert.deepEqual(sampled,[1,4,7,10]);
  assert.deepEqual(reads,[1,5,12]);
  assert.deepEqual(events.filter(([label])=>label==='anchor'),[['anchor',1]]);
  const prohibited=()=>{throw new Error('unexpected supplemental profile')};
  new JointRangeRecovery({vehicles:3,poseEstimator:spy(false),profileFactory:prohibited}).step(packet(1));
  const partial=packet(1,true);
  partial.slamDirectRanges.length=1;
  new JointRangeRecovery({vehicles:3,direct:true,poseEstimator:spy(true),profileFactory:prohibited}).step(partial);
});

test('the map can re-register a past packet while every emitted Direct position stays causal',()=>{
 const survey=start.map(p=>p.slice());
 const plain=spy(true),rows=[],mapPose={step:wire=>{
   const p=plain.step(wire);rows.push(p);
   return p;
 },mapPositions(){
   assert.equal(rows.length,17);
   return rows.map((ps,t)=>ps.map((p,i)=>t===0&&i===0?survey[0]:[p[0],p[1]+1.5]));
 }};
 const fitted=new JointRangeRecovery({vehicles:3,direct:true,mapStride:12,finalT:17,mapHead:'em',poseEstimator:{
   step:wire=>mapPose.step(wire),mapPositions:()=>rows.length===17?mapPose.mapPositions():null
 }});
 const original=new JointRangeRecovery({vehicles:3,direct:true,mapStride:12,finalT:17,mapHead:'em',poseEstimator:spy(true)});
 const before=[];
 for(let t=1;t<=17;t++){
   const frame=fitted.step(packet(t,true)),baseline=original.step(packet(t,true));
   assert.deepEqual(frame.estimatedPoses,baseline.estimatedPoses);
   if(t<17){assert.deepEqual(frame.curves,baseline.curves);before.push([frame,JSON.stringify(frame)]);}
   else{assert.ok(frame.mapUpdated);assert.ok(frame.curves.length);assert.notDeepEqual(frame.curves,baseline.curves);}
 }
 before.forEach(([saved,bytes])=>assert.equal(JSON.stringify(saved),bytes));
});

test('publication refinement consumes canonical sensor data without feeding back its positions or replaying it recursively',()=>{
 const history=[],outputs=[],seen=[];
 const report={step(w,out){
  seen.push({t:w.t,p:copy(out.estimatedPoses),keys:Object.keys(w).sort()});
  assert.ok(!w.configs.some(c=>'pHat_i' in c));
  return {estimatedPoses:out.estimatedPoses.map(([x,y])=>[x+20,y-10]),curves:out.curves};
 }};
 const a=new JointRangeRecovery({vehicles:3,mapHead:'soft-em',mapStride:4,prefixWindow:5,poseEstimator:spy(false),reportRefinement:report});
 const b=new JointRangeRecovery({vehicles:3,mapHead:'soft-em',mapStride:4,prefixWindow:5,poseEstimator:spy(false)});
 for(let t=1;t<=9;t++){
  const out=a.step(packet(t)),base=b.step(packet(t));outputs.push(out);history.push(copy(out));
  assert.deepEqual(seen.at(-1).p,base.estimatedPoses);
  assert.deepEqual(out.estimatedPoses,base.estimatedPoses.map(([x,y])=>[x+20,y-10]));
  assert.deepEqual(out.curves,base.curves);
 }
 assert.equal(seen.length,9);
 assert.deepEqual(outputs,history);
});

test('an initially unregistered Direct receiver retains its relative-only result',()=>{
 const unavailable=new JointRangeRecovery({vehicles:3,direct:true,poseEstimator:spy(true),
  reportRefinement:{step(){throw Error('An initially unregistered fleet must keep its relative-only result');}}});
 const wire=packet(1,true);wire.slamDirectRanges=[];
 const fallback=unavailable.step(wire);assert.deepEqual(fallback.estimatedPoses,[start[0]]);
 assert.equal(fallback.poseEvidence.worldFrameRegistered,false);
});

test('the entrance fallback tapers a longer drive after the declared exit frame',async()=>{
 const {ForwardRangeMotion}=await import('../../drf/range-recovery/forward-motion.mjs');
 for(const direct of [false,true]){
  const motion=new ForwardRangeMotion({direct,coefficients:[1,0,0],exitFrame:100});
  const poses=[[0,0],[2,0]],ranges=direct?[{i:1,j:2,dHat:2}]:[];
  let result;
  for(let t=1;t<=100;t++)result=motion.step(poses,{t,slamDirectRanges:ranges});
  assert.equal(result[0][0],99);
  result=motion.step(poses,{t:101,slamDirectRanges:ranges});
  assert.equal(result[0][0],99.25);
  for(let t=102;t<=120;t++)result=motion.step(poses,{t,slamDirectRanges:ranges});
  assert.ok(result[0][0]>99.25 && result[0][0]<100);
 }
});
