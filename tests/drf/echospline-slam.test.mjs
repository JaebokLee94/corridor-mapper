import test from 'node:test';
import assert from 'node:assert/strict';
import {EchoSplineSlam} from '../../drf/echospline-slam.mjs';
import {EchoComparison,estimateFinalMaps} from '../../drf/echo-comparison.mjs';
import {createPSPTEvaluator,psptSnapshotCsv} from '../../drf/pspt-evaluate.mjs';

const range=(p,q)=>Math.hypot(p[0]-q[0],p[1]-q[1]);
const plus=(p,q)=>p.map((v,i)=>v+q[i]);
// Image-source ranges from one specified infinite reflector, without simulator code.
function measurements(t,{slope=0,level=10,spread=false,shift=[],baseId=1}={}){
  const k=t-1;
  const poses=spread?[[k,0],[k+4,1+k*.08],[k-2,3-k*.04]]:[[k,0],[k,1],[k,3]];
  const scale=2/(1+slope*slope),configs=[];
  for(let i=0;i<3;i++)for(let j=i+1;j<3;j++){
    const [x,y]=poses[i],d=scale*(slope*x+level-y);
    const reflected=[x-slope*d,y+d];
    configs.push({i:i+baseId,j:j+baseId,pHat_i:plus(poses[i],shift[i]??[0,0]),
      pHat_j:plus(poses[j],shift[j]??[0,0]),Sigma_i:[0,0,0],Sigma_j:[0,0,0],
      paths:[{dHat:range(reflected,poses[j]),sigmaD:.4}]});
  }
  return {t,configs};
}
const options={vehicles:3,upper:true,mapStride:4,finalT:15};
const near=(p,q,e=1e-7)=>assert.ok(range(p,q)<e,JSON.stringify({p,q,e}));

test('SLAM abstains before a five-frame fit, then recovers a known horizontal wall with a fixed pose gauge',()=>{
  const model=new EchoSplineSlam(options);
  for(let t=1;t<=15;t++){
    const result=model.step(measurements(t));
    if(t<5){
      assert.deepEqual(result.curves,[]);assert.deepEqual(result.estimatedPoses,[[t-1,0]]);continue;
    }
    assert.equal(result.mapUpdated,t===15||(t-5)%4===0);
    assert.ok(result.curves.flat().length);
    result.curves.flat().forEach(([,y])=>assert.ok(Math.abs(y-10)<.001));
    result.estimatedPoses.forEach((p,i)=>near(p,[t-1,[0,1,3][i]],.001));
  }
});

test('independent unknown-start translations are invisible; translating the first anchor translates the display',()=>{
  const standard=new EchoSplineSlam(options),shifted=new EchoSplineSlam(options),translated=new EchoSplineSlam(options);
  const anchor=[12,-7];
  for(let t=1;t<=15;t++){
    const a=standard.step(measurements(t)),b=shifted.step(measurements(t,{baseId:0,shift:[[0,0],[17,-31],[-2,9]]}));
    const c=translated.step(measurements(t,{shift:[anchor,[-28,15],[8,-11]]}));
    assert.deepEqual(a,b);
    assert.deepEqual(c.curves,a.curves.map(line=>line.map(p=>plus(p,anchor))));
    assert.deepEqual(c.estimatedPoses,a.estimatedPoses.map(p=>plus(p,anchor)));
    const fresh=new EchoSplineSlam(options);
    let replay;for(let k=1;k<=t;k++)replay=fresh.step(measurements(k));
    assert.deepEqual(a,replay);
  }
});

test('a pose refinement changes the inferred starts for displaced vehicles and an inclined reflector',()=>{
  const a=new EchoSplineSlam({...options,poseSteps:0}),b=new EchoSplineSlam({...options,poseSteps:1});
  let changed=false;
  for(let t=1;t<=15;t++){
    const w=measurements(t,{slope:.16,spread:true});
    const base=a.step(w),refined=b.step(w);
    if(base.estimatedPoses.length && refined.estimatedPoses.length){
      near(refined.estimatedPoses[0],base.estimatedPoses[0]);
      changed||=refined.estimatedPoses.some((p,k)=>range(p,base.estimatedPoses[k])>.001);
    }
  }
  assert.ok(changed,'A measured prefix must accept a nonzero pose refinement');
});

test('a rejected incomplete packet leaves SLAM ready for valid inputs, final-only and online outputs match',async()=>{
  const m=new EchoSplineSlam(options),w=measurements(1);
  assert.throws(()=>m.step({...w,configs:w.configs.slice(0,1)}),/each vehicle/);
  assert.throws(()=>m.step({...w,t:2}),/consecutive/);
  assert.equal(m.first,undefined);
  const input={scene:'paper-upper',vehicles:3,snapshots:9,rightMethod:'spline-slam',slamMapStride:7,slamPoseSteps:1};
  const model=new EchoComparison(input,undefined,'guarded'),wires=[];
  let last;
  for(let t=1;t<=9;t++){const packet=measurements(t);if(t===1)packet.slamKnownStarts=[[0,0],[0,1],[0,3]];wires.push(packet);last=await model.stepSide('guarded',packet);}
  assert.equal(last.mapUpdated,true);
  const final=await estimateFinalMaps(input,undefined,wires);
  assert.deepEqual(final.guarded.estimatedPoses,last.estimatedPoses);
  assert.deepEqual(final.guarded.curves,last.curves);
  const truth=wires.map(({t,configs})=>({t,configs:[],p:configs.slice(0,2).map(c=>c.pHat_j)}));
  truth.forEach((row,i)=>row.p.unshift([i,0]));
  const evaluator=createPSPTEvaluator({input,walls:[[[0,10],[12,10]]],truth},{});
  const held={curves:[],candidates:[],estimatedPoses:[[100,100],[11,5],[8,3]]};
  const score=evaluator.step({t:9,...held},{diagnostics:{}});
  assert.equal(score.poseRmseM,Math.sqrt(25/2));
  const [header,row]=psptSnapshotCsv([{t:9}],[score],{includePose:true}).trim().split('\r\n');
  assert.equal(header.split(',').at(-1),'nonreference_vehicle_position_rmse_m');
  assert.equal(Number(row.split(',').at(-1)),score.poseRmseM);
  model.close();
});

test('shared-link profiles recover hidden horizontal offsets from shifted range curves',async()=>{
  const {estimateStartX}=await import('../../drf/slam-range-profile.mjs');
  // For link (i,j), sample the same curved profile at x+(x_i+x_j)/2. Constant
  // link-height offsets cancel. Ground-truth starts never enter estimateStartX.
  const starts=[0,-6,4],levels=[2,5,-1],frames=[];
  for(let t=0;t<50;t++){
    const links=[];
    for(let i=0;i<3;i++)for(let j=i+1;j<3;j++){
      const x=t+(starts[i]+starts[j])/2;
      links.push({i,j,paths:[{dHat:30+.004*x*x+Math.sin(x/5)-levels[i]-levels[j]}]});
    }
    frames.push({moves:[[t,0],[t,0],[t,0]],links});
  }
  assert.deepEqual(estimateStartX(frames,3,1),starts);
  assert.equal(estimateStartX(frames.slice(0,3),3,1),null);
});

test('both SLAM modes keep the surveyed V1 anchor, regardless of the independent odometry origins',()=>{
  const anchor=[30,-12],shift=[[7,5],[-300,21],[24,95]];
  for(const useDirectRanges of [false,true]){
    const base=new EchoSplineSlam({...options,useDirectRanges}),biased=new EchoSplineSlam({...options,useDirectRanges});
    for(let t=1;t<=15;t++){
      const a=measurements(t),b=measurements(t,{shift});
      const ranges=a.configs.map(({i,j,pHat_i,pHat_j})=>({i,j,dHat:range(pHat_i,pHat_j),sigmaD:.4}));
      // Subsequent noisy odometry is the only source of V1 movement.
      const noise=t%2===0?[.25,-.125]:[0,0];
      for(const packet of [a,b])for(const c of packet.configs)if(c.i===1)c.pHat_i=plus(c.pHat_i,noise);
      const sensors={slamDirectRanges:ranges,...(t===1?{slamAnchorStart:anchor}:{})};
      const reference=base.step({...a,...sensors}),actual=biased.step({...b,...sensors});
      assert.deepEqual(actual,reference);
      assert.deepEqual(actual.anchorWorld,anchor);
      near(actual.estimatedPoses[0],plus(plus(anchor,[t-1,0]),noise));
    }
  }
});

test('independent relative motions recover world poses from causal ranges even without reflected paths',()=>{
  const anchor=[12,-4],starts=[[0,0],[3,-2],[-1,4]];
  const ranged=new EchoSplineSlam({...options,useDirectRanges:true});
  const echoOnly=new EchoSplineSlam(options);
  for(let t=1;t<=5;t++){
    const k=t-1,moves=[[k,0],[k+k*.2,k*k*.08],[k-k*k*.11,.4*k]];
    const poses=moves.map((p,i)=>plus(starts[i],p)),directRanges=[];
    for(let i=0;i<3;i++)for(let j=i+1;j<3;j++)directRanges.push({i,j,dHat:range(poses[i],poses[j]),sigmaD:0});
    const measured={t,moves,links:[],directRanges,...(t===1?{anchorStart:anchor}:{})};
    const result=ranged.stepSensor(measured);
    assert.deepEqual(echoOnly.stepSensor(measured).estimatedPoses,[plus(anchor,moves[0])]);
    assert.deepEqual(result.curves,[]);
    if(t===5)result.estimatedPoses.forEach((p,i)=>near(p,plus(anchor,poses[i]),1e-7));
    assert.equal(result.estimatedPoses.length,t===5?3:1);
  }
});

test('a rigid translating range-only fleet cannot identify its orientation; invalid packets do not advance the prefix',()=>{
  const slam=new EchoSplineSlam({...options,useDirectRanges:true});
  const moves=[[0,0],[0,0],[0,0]],ranges=[{i:0,j:1,dHat:3,sigmaD:.5},{i:0,j:2,dHat:4,sigmaD:.5},{i:1,j:2,dHat:5,sigmaD:.5}];
  assert.throws(()=>slam.stepSensor({t:1,moves,links:[],directRanges:[ranges[0],ranges[0]]}),/direct range/);
  for(let t=1;t<=5;t++){
    const frame={t,moves:moves.map(()=>[t-1,0]),links:[],directRanges:ranges};
    if(t===3)assert.throws(()=>slam.stepSensor({...frame,anchorStart:[1,2]}),/first snapshot/);
    const out=slam.stepSensor(frame);
    assert.deepEqual(out.estimatedPoses,[[t-1,0]]);
  }
});

test('direct-range constraints weight sensor uncertainty and use both endpoints with V1 pinned',async()=>{
  const {directObjective,rangeWeight}=await import('../../drf/slam-direct-ranges.mjs');
  const starts=[[0,0],[3,2],[1,-1]],moves=[[0,0],[1,0],[0,0]];
  const ranges=[{i:0,j:1,dHat:4,weight:rangeWeight(.2,.03)},{i:1,j:2,dHat:3,weight:rangeWeight(.4,.03)}];
  const frames=[{moves,directRanges:ranges}],h=Array.from({length:4},()=>Array(4).fill(0)),b=Array(4).fill(0);
  const expected=.5*ranges[0].weight*(Math.sqrt(20)-4)**2+.5*ranges[1].weight*(Math.sqrt(18)-3)**2;
  assert.ok(Math.abs(directObjective(frames,starts,h,b)-expected)<1e-12);
  assert.ok(rangeWeight(.2,0)>rangeWeight(.4,0));
  for(let j=0;j<4;j++){
    const perturbed=starts.map(p=>p.slice()),i=1+(j>>1),axis=j%2,eps=1e-5;
    perturbed[i][axis]+=eps;const hi=directObjective(frames,perturbed);
    perturbed[i][axis]-=2*eps;const lo=directObjective(frames,perturbed);
    assert.ok(Math.abs((hi-lo)/(2*eps)+b[j])<1e-7);
  }
});

test('missing direct ranges leave a legacy common-tangent fit identical to echo-only for every prefix',()=>{
  const opts={...options,initializer:'common-tangent',finalT:27},a=new EchoSplineSlam(opts),b=new EchoSplineSlam({...opts,useDirectRanges:true});
  for(let t=1;t<=27;t++){
    const w=measurements(t,{slope:.08,spread:true});
    assert.deepEqual(a.step(w),b.step({...w,slamDirectRanges:[]}));
  }
});

test('repeated rigid ranges recover the measured formation up to its two echo-aligned handednesses',async()=>{
  const {rangeShape,alignRangeShape}=await import('../../drf/slam-direct-ranges.mjs');
  const starts=[[0,0],[-3,2],[4,-1],[2,5]],frames=[];
  for(const error of [-.12,.12]){
    const directRanges=[];
    for(let i=0;i<4;i++)for(let j=i+1;j<4;j++)directRanges.push({i,j,dHat:range(starts[i],starts[j])+error,weight:1});
    frames.push({moves:starts.map(()=>[frames.length,0]),directRanges});
  }
  const shape=rangeShape(frames,4);
  for(let i=0;i<4;i++)for(let j=i+1;j<4;j++)assert.ok(Math.abs(range(shape[i],shape[j])-range(starts[i],starts[j]))<1e-8);
  const aligned=alignRangeShape(shape,starts,false);
  assert.ok(aligned.some(points=>points.every((p,i)=>range(p,starts[i])<.001)));
  assert.ok(aligned.some(points=>points.every((p,i)=>range(p,[-starts[i][0],starts[i][1]])<.001)));
});

test('ranges under one-axis relative motion leave a reflection unresolved without echo evidence',()=>{
  const slam=new EchoSplineSlam({vehicles:2,useDirectRanges:true,upper:true});
  for(let t=1;t<=5;t++){
    const moves=[[t-1,0],[t-1,.75*(t-1)]],dHat=Math.hypot(3,2+moves[1][1]);
    const result=slam.stepSensor({t,moves,links:[],directRanges:[{i:0,j:1,dHat,sigmaD:0}]});
    assert.deepEqual(result.estimatedPoses,[[t-1,0]]);
  }
});

test('relative manoeuvres far below the declared range noise cannot supply heading from ranging alone',()=>{
  const slam=new EchoSplineSlam({vehicles:2,useDirectRanges:true,upper:true});
  for(let t=1;t<=5;t++){
    const k=t-1,moves=[[k,0],[k+.001*k,.001*k*k]];
    const dHat=Math.hypot(3+.001*k,2+.001*k*k)+(k%2?.2:-.2);
    const out=slam.stepSensor({t,moves,links:[],directRanges:[{i:0,j:1,dHat,sigmaD:1}]});
    assert.deepEqual(out.estimatedPoses,[[k,0]]);
  }
});

test('fixed surveyed starts plus causal odometry give every world pose, independently of echoes, truth and direct ranges',()=>{
  const starts=[[22,-7],[11,5],[-3,-17]],model=new EchoSplineSlam({...options,allStartsKnown:true});
  assert.throws(()=>model.step(measurements(1)),/every surveyed starting position/);
  for(let t=1;t<=15;t++){
    const w=measurements(t,{spread:true,shift:[[543,10],[-99,-10],[56,89]]});
    if(t===1)w.slamKnownStarts=starts.map(p=>p.slice());
    Object.defineProperties(w,{slamDirectRanges:{get(){throw Error('read forbidden range');}},
      truth:{get(){throw Error('read ground truth');}},slamAnchorStart:{get(){throw Error('read other receiver');}}});
    // Independent odometry displacement per vehicle. Deliberately suppress all
    // echoes so that no wall or echo-based pose update can supply these answers.
    for(const c of w.configs)c.paths=[];
    if(t===2)assert.throws(()=>model.step({...measurements(t),slamKnownStarts:starts}),/snapshot 1/);
    const result=model.step(w),k=t-1;
    assert.deepEqual(result.knownStartsWorld,starts);
    assert.deepEqual(result.anchorWorld,starts[0]);
    result.estimatedPoses.forEach((p,i)=>near(p,plus(starts[i],[k,[0,.08*k,-.04*k][i]])));
    assert.deepEqual(result.curves,[]);
    result.knownStartsWorld[0][0]=0;result.estimatedPoses[0][1]=0;
    if(t===1)w.slamKnownStarts[2][0]=99;
  }
});

test('the selected no-range estimator applies calibrated causal odometry to all surveyed vehicles; ranging remains independent',async()=>{
  const opts={scene:'paper-upper',vehicles:3,snapshots:9,sigmaP:.3,rightMethod:'spline-slam'};
  const run=new EchoComparison(opts,undefined,'guarded'),ranged=new EchoComparison({...opts,rightMethod:'spline-slam-range'},undefined,'guarded');
  const starts=[[3,4],[-1,5],[7,-8]];
  for(let t=1;t<=9;t++){
    const w=measurements(t);
    if(t===1)w.slamKnownStarts=starts;
    // Only the first absolute odometry reading has a 1 m x error, for every vehicle.
    for(const c of w.configs){c.paths=[];if(t===1){c.pHat_i[0]++;c.pHat_j[0]++;}}
    const result=await run.stepSide('guarded',w);
    if(t===9)result.estimatedPoses.forEach((p,i)=>near(p,[starts[i][0]+8-11/21,starts[i][1]]));
    assert.equal(ranged.slam.odometry,undefined);
  }
  run.close();ranged.close();
});
