import assert from 'node:assert/strict';
import test from 'node:test';
import {makeApSlam} from '../../drf/ap-slam.mjs';
import {EchoComparison} from '../../drf/echo-comparison.mjs';
import {simulatorPageSettings} from '../../drf/experiment-settings.mjs';

const cfg=simulatorPageSettings({scene:'layered',wallSide:'upper',route:'free',vehicles:3,snapshots:100,
  rightMethod:'spline-slam-range',slamVariant:'geometry',apMode:'uniform24',sigmaD:.4});
const sites=[[-5,5],[0,-40]],points=[[10,5],[-9,-10],[3,-11]]; // Both sides of 9x+y+40=0.
const distance=([x,y],[a,b])=>Math.hypot(x-a,y-b);

// Independent exact observations. Reverse both AP rows and direct pair endpoints.
function packet(t,p=points){
  const ranges=p.flatMap((q,i)=>sites.map((a,k)=>[i,-k-1,distance(q,a),12])).reverse();
  const slamDirectRanges=p.flatMap((q,i)=>p.slice(0,i).map((a,j)=>({i:i+1,j:j+1,dHat:distance(q,a)})));
  return {t,configs:[],slamAP:{ranges},slamDirectRanges,...(t===1?{slamAnchorStart:p[0].slice()}:{})};
}

test('Direct disambiguates opposite AP mirrors using V1 alone, independently of vehicle order',()=>{
  for(const order of [[0,1,2],[0,2,1],[1,2,0]]){
    const p=order.map(i=>points[i]),solver=makeApSlam(cfg);
    for(const t of [1,2]){
      const result=solver.step(packet(t,p));
      assert.deepEqual(result.anchorWorld,p[0]);
      assert.equal(result.posePopulation,'all');
      assert(!('knownStartsWorld' in result));
      assert.equal(result.poseEvidence.directRangeCount,3);
      assert.equal(result.poseEvidence.observedVehicles,3);
      assert.equal(result.poseEvidence.apRanges,72);
      assert.equal(result.poseEvidence.priorOnly,false);
      for(const [i,q] of p.entries())assert(distance(result.estimatedPoses[i],q)<1e-8);
    }
  }
});

test('Direct requires exactly one V1 survey, valid direct links and both 12-sample AP means per vehicle',()=>{
  const solver=makeApSlam(cfg);
  for(const slamAnchorStart of [undefined,[],[1],[1,NaN],points])
    assert.throws(()=>solver.step({...packet(1),slamAnchorStart}),/V1/);
  assert.throws(()=>solver.step({...packet(1),slamKnownStarts:points}),/V1/);
  for(const t of [1,2]){
    const wire=packet(t),{ranges}=wire.slamAP;
    if(t===2){
      assert.throws(()=>solver.step({...wire,slamAnchorStart:points[0]}),/V1/);
      assert.throws(()=>solver.step({...wire,slamKnownStarts:points}),/V1/);
    }
    for(const bad of [ranges.slice(1),[ranges[0],...ranges],ranges.map(([i,j,d])=>[i,j,d,j===-1?11:13])])
      assert.throws(()=>solver.step({...wire,slamAP:{ranges:bad}}),/AP/);
    assert.throws(()=>solver.step({...wire,slamDirectRanges:undefined}),/direct range/);
    const reversed={...wire.slamDirectRanges[0],i:1,j:2};
    assert.throws(()=>solver.step({...wire,slamDirectRanges:[...wire.slamDirectRanges,reversed]}),/repeated/);
    solver.step(wire);
  }
});

test('a post-survey direct range residual changes the joint fit while AP ranges remain fixed',()=>{
  const solver=makeApSlam(cfg),wire=packet(2);
  solver.step(packet(1));
  wire.slamDirectRanges[0].dHat+=.4;
  const [a,b]=solver.step(wire).estimatedPoses;
  const increase=distance(a,b)-distance(points[0],points[1]);
  assert(increase>0 && increase<.4);
});

test('EchoComparison uses the Direct AP protocol and projects only measured ranges after the survey',async()=>{
  const model=new EchoComparison(cfg,undefined,'guarded');
  try{
    const {parameters:p}=model.protocol.guarded;
    assert.equal(p.useDirectRanges,true);
    assert.equal(p.knownStartVehicles,'reference-only');
    assert.equal(p.learnedMotion,false);
    assert.equal(p.firstAPSnapshot,1);
    assert.equal(p.meanReadingsPerVehicle,24);
    assert.deepEqual(p.fixedAPs,sites);
    const forbidden=()=>assert.fail('Undeclared position data reached Direct');
    for(let t=1;t<=5;t++){
      const wire=packet(t);
      // Reflection across a horizontal wall at y=20 m.
      wire.configs=wire.slamDirectRanges.map(({i,j})=>{
        const [x,y]=points[j-1];
        return {i,j,paths:[{dHat:distance(points[i-1],[x,40-y])}],get pHat_i(){forbidden();},get pHat_j(){forbidden();}};
      });
      Object.defineProperty(wire,'slamKnownStarts',{get:forbidden});
      if(t>1)Object.defineProperty(wire,'slamAnchorStart',{get:forbidden});
      const out=await model.stepSide('guarded',wire);
      assert(out.estimatedPoses.flat().every(Number.isFinite));
      assert.equal(out.poseEvidence.apRanges,72);
      assert(!('knownStartsWorld' in out));
      if(t===5)assert(out.mapUpdated && out.curves.some(line=>line.length>=2));
    }
  }finally{model.close();}
});

test('Timed 24 recovers affine AP ranges from their two most recent raw means',()=>{
  // At t=1 the Direct receiver samples at the survey time. From t=2 onward
  // the mean sample age is 1/4 frame, so linear extrapolation must be exact.
  const instant=makeApSlam(cfg),timed=makeApSlam({...cfg,apMode:'timed24'});
  const change=([i,j,d,k],age)=>[i,j,d+age*(i+1)*j*.125,k];
  for(let t=1;t<=5;t++){
    const a=packet(t),b=packet(t);
    a.slamAP.ranges=a.slamAP.ranges.map(row=>change(row,t-1));
    b.slamAP.ranges=b.slamAP.ranges.map(row=>change(row,t===1?0:t-1.25));
    if(t%2===0)b.slamAP.ranges.reverse();
    const x=instant.step(a).estimatedPoses,y=timed.step(b).estimatedPoses;
    for(let i=0;i<x.length;i++)assert(distance(x[i],y[i])<1e-8);
  }
});
