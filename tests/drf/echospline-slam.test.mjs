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
      assert.deepEqual(result.curves,[]);assert.deepEqual(result.estimatedPoses,[]);continue;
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
  for(let t=1;t<=9;t++){const packet=measurements(t);wires.push(packet);last=await model.stepSide('guarded',packet);}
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
