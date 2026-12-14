import assert from 'node:assert/strict';
import test from 'node:test';
import {makeApSlam} from '../../drf/ap-slam.mjs';
import {apLayouts,apPlans,allocatePairs,measureAP} from '../../drf/ap-ranges.mjs';
import {createRng} from '../../drf/rng.mjs';
import {receiverWire} from '../../drf/slam-measurements.mjs';

const input={rightMethod:'spline-slam',slamVariant:'geometry',vehicles:3,sigmaD:.4,wallSide:'upper',snapshots:5,apMode:'fixed1'};
const starts=[[0,0],[10,0],[3,3]];
const frame=(t,ranges=[])=>({t,configs:[],slamAP:{ranges},...(t===1?{slamKnownStarts:starts}:{})});

test('single surveyed AP reduces to a scalar Gaussian update along its radius',()=>{
  const solver=makeApSlam(input);
  solver.step(frame(1));
  const {estimatedPoses:[[x,y]],poseEvidence}=solver.step(frame(2,[[0,-1,42]]));
  assert.equal(x,0);
  assert(Math.abs(y-2*1.5**2/(1.5**2+.4**2))<1e-9);
  assert.equal(poseEvidence.apRanges,1);
});

test('fixed AP ranges use surveyed sites and common noise, only on the matching receiver',()=>{
  const truth=[[3,-36],[60,0],[0,0]];
  const exact=measureAP(apLayouts.fixed2,truth,2,123,0);
  assert.deepEqual(exact.ranges.slice(0,3),[[0,-1,5],[1,-1,Math.sqrt(5200)],[2,-1,40]]);
  assert.deepEqual(exact.ranges.at(-1),[2,-2,Math.hypot(100,40)]);
  const pair=measureAP(apLayouts.fixed2,truth,2,123,.4);
  assert.deepEqual(pair.ranges.slice(0,3),measureAP(apLayouts.fixed1,truth,2,123,.4).ranges);
  const wire=frame(2,pair.ranges);
  assert(!('slamAP' in receiverWire(wire,'spline-slam')));
  assert(!('slamAP' in receiverWire(wire,'spline-slam-range',input)));
  assert.throws(()=>receiverWire(wire,'spline-slam',input),/incompatible/);
  assert.deepEqual(receiverWire(wire,'spline-slam',{apMode:'fixed2'}),wire);
});

test('each fixed layout preserves a stationary survey under exact independent ranges',()=>{
  for(const [apMode,sites] of Object.entries(apLayouts)){
    const solver=makeApSlam({...input,apMode});
    for(const [x,y] of sites)assert(x<=0||x>=100||y<=-35);
    for(const [k,[x,y]] of sites.entries())
      for(const [a,b] of sites.slice(0,k))assert(Math.hypot(a-x,b-y)>=5);
    solver.step(frame(1));
    const plan=apPlans[apMode];
    const ranges=starts.flatMap(([x,y],i)=>sites.map(([a,b],k)=>[i,-1-k,Math.sqrt((a-x)**2+(b-y)**2),...(plan?[plan.m]:[])]));
    const result=solver.step(frame(2,ranges));
    assert.equal(result.poseEvidence.apRanges,sites.length*3*(plan?.m??1));
    assert(result.estimatedPoses.every(([x,y],i)=>Math.hypot(x-starts[i][0],y-starts[i][1])<1e-9));
  }
});

test('no vehicle may provide an AP range, duplicate an edge or supply a second survey',()=>{
  const solver=makeApSlam(input);
  assert.throws(()=>makeApSlam({...input,rightMethod:'spline-slam-range'}),/supported AP layout/);
  assert.throws(()=>makeApSlam({...input,apMode:'mobile'}),/layout/);
  assert.throws(()=>solver.step(frame(2)),/consecutive/);
  assert.throws(()=>solver.step(frame(1,[[0,-1,8]])),/Invalid AP/);
  solver.step(frame(1));
  for(const ranges of [[[1,0,3]],[[1,-1,8],[1,-1,8]],[[0,-2,7]],[[0,-1,NaN]],[[3,-1,5]]])
    assert.throws(()=>solver.step(frame(2,ranges)),RangeError);
  assert.throws(()=>solver.step({...frame(2),slamKnownStarts:starts}),/surveyed starts/);
});

test('minimax allocation agrees with exhaustive 3-car covariance search and limits degenerate angles',()=>{
  const first=[3,6,10],second=[4,7,5.1],plan=apPlans.adaptive6;
  const q=allocatePairs(first,second,25,.4,plan);
  // Independent inverse of the 2x2 information matrix via its trace and determinant.
  const worst=ks=>Math.max(...ks.map((k,i)=>{
    const L=(first[i]**2+second[i]**2-25)/(2*first[i]*second[i]),u=k/.16,p=1/2.25;
    return (2*p+2*u)/(p*p+2*p*u+u*u*(1-L*L));
  }));
  let best=Infinity;
  for(let x=1;x<=6;x++)for(let y=1;y<=6;y++){
    const z=9-x-y;
    if(z>=1&&z<=6)best=Math.min(best,worst([x,y,z]));
  }
  assert.equal(q.reduce((a,b)=>a+b,0),9);
  assert(q[2]>q[0]);
  assert(Math.abs(worst(q)-best)<1e-10);
  assert.deepEqual(allocatePairs(second,first,25,.4,plan),q);
  for(const c of [0,-1,30]){
    const k=allocatePairs([3,3,c],[4,4,2],25,.4,plan);
    assert.equal(k[2],6);
    assert.equal(k[0]+k[1],3);
  }
});

test('pilot pair is paid for once and compressed means survive both packet projections',()=>{
  const seed=194,sigma=.4;
  for(const [apMode,plan] of Object.entries(apPlans)){
    const cfg={...input,apMode},anchors=apLayouts[apMode];
    const {ranges}=measureAP(anchors,starts,2,seed,sigma,plan,false,starts,[]);
    assert.equal(ranges.length,6);
    if(plan.mode==='target')assert(ranges.every(r=>r[3]>=1&&r[3]<=12));
    else assert.equal(ranges.reduce((s,r)=>s+r[3],0),6*plan.m);
    for(const [i,k,mean,count] of ranges){
      const [x,y]=starts[i],[a,b]=anchors[-k-1];
      let sum=0;
      for(let j=0;j<count;j++)sum+=Math.hypot(a-x,b-y)+sigma*createRng(seed,'ap',i,2,2*j-k-1).normal();
      assert.equal(mean,sum/count);
      if(plan.mode==='uniform')assert.equal(count,plan.m);
    }
    const packet=frame(2,ranges);
    assert.deepEqual(receiverWire(receiverWire(packet,'spline-slam',cfg),'spline-slam',cfg),packet);
    const model=makeApSlam(cfg);
    model.step(frame(1));
    for(const bad of [0,1.5,plan.m*2+1,NaN,undefined]){
      const copy=structuredClone(packet);
      copy.slamAP.ranges[0][3]=bad;
      assert.throws(()=>model.step(copy),/AP/);
    }
    if(!plan.limited)assert.throws(()=>model.step(frame(2,ranges.slice(1))),/budget/);
    assert.equal(model.step(packet).poseEvidence.apRanges,ranges.reduce((s,r)=>s+r[3],0));
  }
});

test('Timed 24 samples the moving vehicle at twelve known times using the Uniform 24 noise slots',()=>{
  const sites=apLayouts.timed24,plan=apPlans.timed24,seed=12,p=[[7,5]],previous=[[-4,5]];
  const sample=(t,sigma,prior,mode=plan)=>measureAP(sites,p,t,seed,sigma,mode,true,prior);
  assert.deepEqual(sample(1,.4),sample(1,.4,undefined,apPlans.uniform24));
  for(const bad of [undefined,[],[[0,NaN]],[[5]]])assert.throws(()=>sample(2,0,bad),/previous/);
  const exact=sample(2,0,previous).ranges,noisy=sample(2,.4,previous).ranges,now=sample(2,.4,undefined,apPlans.uniform24).ranges;
  // The first AP sees a radial path from 1 to 12 m, sampled at mean fraction 0.75.
  assert(Math.abs(exact[0][2]-9.25)<1e-12);
  const transverse=Array.from({length:12},(_,j)=>Math.hypot(2.6+.3*j,45)).reduce((a,b)=>a+b,0)/12;
  assert(Math.abs(exact[1][2]-transverse)<1e-12);
  for(const [k,[a,b]] of sites.entries()){
    const jitter=now[k][2]-Math.hypot(7-a,5-b);
    assert(Math.abs(noisy[k][2]-exact[k][2]-jitter)<1e-12);
    assert.equal(noisy[k][3],12);
  }
});

test('target policy stops at the predicted trace threshold, including its initial sample',()=>{
  const plan=apPlans.target12;
  // At right angles, trace=2/(1/1.5²+k/.4²). At 0 degrees one axis cannot improve.
  assert.deepEqual(allocatePairs([3,4,5],[4,3,10],25,.4,plan),[2,2,12]);
  assert.deepEqual(allocatePairs([3],[4],25,.2,plan),[1]);
});
