import assert from 'node:assert/strict';
import test from 'node:test';
import {shape} from '../../drf/upper-trained/general/temporal-direct/shape.mjs';
import {JointDirect} from '../../drf/upper-trained/general/temporal-direct/joint.mjs';
import {EchoComparison} from '../../drf/echo-comparison.mjs';
import {simulatorSettings,experimentSettings} from '../../drf/experiment-settings.mjs';
import {temporalPoseRevision} from '../../drf/near-echo-revision.mjs';
import {fixture,truth} from './fixtures/upper-trained-packets.mjs';

test('exact range registration preserves a translated, rotated or mirrored fleet in its given frame',()=>{
  for(const n of [3,10]){
    const wire=fixture(n,true,1),p=truth(n).truth[0].p;
    for(const sign of [1,-1]){
      const target=p.map(([x,y])=>[60-y,4+sign*x]);
      const fitted=shape(wire,target);
      for(const [i,[x,y]] of fitted.entries())assert.ok(Math.hypot(x-target[i][0],y-target[i][1])<1e-7);
    }
  }
});

test('the joint observer accepts only the first V1 survey, keeps held maps, and handles a lost link',()=>{
  const model=new JointDirect(3,'upper'),baseline=truth(3),curves=[[[0,23],[100,23]]];
  let prior;
  for(let t=1;t<=4;t++){
    const packet=fixture(3,true,t);
    delete packet.slamAnchorHeadingRad;
    if(t===2)packet.configs=[];
    if(t===3)packet.slamDirectRanges.pop();
    const initial=structuredClone(packet);
    const result=model.step(packet,{estimatedPoses:baseline.truth[t-1].p,curves});
    assert.deepEqual(packet,initial);
    if(t===1)assert.deepEqual(result.estimatedPoses[0],packet.slamAnchorStart);
    if(t===2)assert.equal(prior.curves,result.curves);
    if(t===3)assert.equal(result.curves,curves);
    assert.ok(result.estimatedPoses.every(([x,y],i)=>Number.isFinite(x+y)&&(!prior||x>prior.estimatedPoses[i][0])));
    prior=result;
  }
});

test('joint refinement is exclusive to current Direct and preserves earlier temporal replays',()=>{
  for(const direct of [false,true]){
    const live=simulatorSettings({scene:'layered',wallSide:'upper',vehicles:3,snapshots:100,
      rightMethod:direct?'spline-slam-range':'spline-slam'});
    for(const old of [false,true]){
      const input=old?experimentSettings({...live,independentPoseRevision:temporalPoseRevision}):live;
      const engine=new EchoComparison(input,[0,100],'guarded');
      try{
        assert.equal(engine.upperTrained.temporalRangeFit,true);
        assert.equal(engine.upperTrained.jointRangeFit,direct&&!old);
        assert.equal(engine.slamInitialHeading,false);
      }finally{engine.close();}
    }
  }
});
