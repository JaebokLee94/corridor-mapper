import test from 'node:test';
import assert from 'node:assert/strict';
import {simulatorSettings,experimentSettings} from '../../drf/experiment-settings.mjs';
import {createSceneGeometry,generateSnapshot,normalizeInput,truePoses} from '../../drf/scenario.mjs';
import {evaluateWall} from '../../drf/wall.mjs';
import {matchesPhysicalSettings} from '../../drf/paper-preset.mjs';
import {truthCacheKey} from '../../drf/truth-cache.mjs';
import {receiverWire} from '../../drf/slam-measurements.mjs';

const free=(options={})=>simulatorSettings({scene:'layered',wallSide:'upper',route:'free',
  rightMethod:'spline-slam-range',seed:17,vehicles:10,snapshots:100,roughness:0,lambda0:0,resolution:.6,...options});

test('free keeps the same accepted wall as archived random and a distinct physical key',()=>{
  const input=free(),legacy=free({route:'random'}),g=createSceneGeometry(input),old=createSceneGeometry(legacy);
  assert.equal(input.trajectory,'slam-layered-free');
  assert.deepEqual(experimentSettings(input),input);
  assert.deepEqual(g.spans,old.spans);
  assert.notEqual(truthCacheKey(input),truthCacheKey(legacy));
  assert.notEqual(truthCacheKey(input),truthCacheKey(free({speedProfile:'variable'})));
  assert.equal(matchesPhysicalSettings(input,g),true);
  assert.equal(matchesPhysicalSettings(input,old),false);
  assert.throws(()=>normalizeInput({...input,route:'random'}),/free route/);
  assert.throws(()=>normalizeInput({...input,wallSide:'both'}),/upper wall/);
  const reconstructed=structuredClone(g.wallModel);
  for(const rightMethod of ['spline-slam','spline-slam-range','wmp']){
    const small=free({rightMethod,vehicles:3,snapshots:30,sigmaD:.7}),short=createSceneGeometry(small);
    for(const t of [1,3.5,30]){
      const p=truePoses(t,20,reconstructed).slice(0,3);
      assert.deepEqual(truePoses(t,3,short.wallModel,small.trajectory),p);
      p[0][0]=-1;
      assert.ok(truePoses(t,3,reconstructed)[0][0]>=0);
    }
  }
});

test('independent starts, stops, restarts, reversals, overtaking and large lateral excursions',()=>{
  for(const speedProfile of ['native','variable']){
    const {wallModel:m}=createSceneGeometry(free({speedProfile,seed:1}));
    let prev=truePoses(1,20,m),reverse=false,restarted=false,pass=false,cross=false;
    const paused=new Set(),lo=prev.map(p=>p[1]),hi=lo.slice();
    for(let t=2;t<=100;t++){
      const q=truePoses(t,20,m);
      for(const [v,[x,y]] of q.entries()){
        const [a,b]=prev[v];
        if(x===a && y===b)paused.add(v);
        else if(paused.has(v))restarted=true;
        if(x<a)reverse=true;
        if(v && (x-q[0][0])*(a-prev[0][0])<0)pass=true;
        if(v && (y-q[0][1])*(b-prev[0][1])<0)cross=true;
        lo[v]=Math.min(lo[v],y);hi[v]=Math.max(hi[v],y);
      }
      prev=q;
    }
    assert.ok(restarted && reverse && pass && cross);
    assert.ok(hi.some((y,v)=>y-lo[v]>=40));
    assert.ok(prev.some(([x])=>x<50));
  }
});

test('swept vehicle separation and upper wall clearance hold between snapshots',()=>{
  for(const settings of [{seed:1},{seed:118,speedProfile:'variable'},{seed:9831,deltaD:1,sigmaDGeometry:2}]){
    const {wallModel:m,cameraBounds}=createSceneGeometry(free({...settings,vehicles:20,snapshots:120}));
    let last=truePoses(1,20,m);
    for(let t=2;t<=120;t++){
      const next=truePoses(t,20,m);
      for(const [i,[x,y]] of next.entries())for(let j=0;j<i;j++){
        // Point-to-line distance from the origin in the relative-motion frame.
        const ax=last[i][0]-last[j][0],ay=last[i][1]-last[j][1],bx=x-next[j][0],by=y-next[j][1];
        const dot=ax*bx+ay*by,aa=ax*ax+ay*ay,bb=bx*bx+by*by;
        const min=dot<Math.min(aa,bb)?Math.abs(ax*by-ay*bx)/Math.hypot(bx-ax,by-ay):Math.sqrt(Math.min(aa,bb));
        assert.ok(min>=1.2-1e-10);
      }
      for(const u of [0,.25,.5,.75,1])for(const [x,y] of truePoses(t-1+u,20,m)){
        assert.ok(x>=.6 && x<=99.4 && y>=-19.4 && y>=cameraBounds[2] && y<=cameraBounds[3]);
        for(const dx of [-.6,0,.6])assert.ok(evaluateWall(m,x+dx,1).value-y>=1-1e-9);
      }
      last=next;
    }
  }
});

test('free excludes previous motion settings and sends only surveyed starts and range observations',()=>{
  for(const rightMethod of ['spline-slam-range','spline-slam']){
    const raw={...free({rightMethod,vehicles:3}),slamForwardOnly:true,slamInitialHeading:true,
      requireInitialV1Heading:true,directBank:true,directPredict:true,driveFromEntrance:true,driveToWallEnd:true};
    const input=experimentSettings(raw),g=createSceneGeometry(input);
    for(const key of ['slamForwardOnly','directBank','directPredict','slamInitialHeading','requireInitialV1Heading',
      'driveFromEntrance','driveToWallEnd','mapCalibration','randomWallReadoutRevision','randomPoseReadoutRevision'])
      assert.equal(input[key],undefined,key);
    for(const t of [1,2]){
      const {truth,wire}=generateSnapshot(raw,g.spans,t,g.wallModel);
      const rx=receiverWire(wire,rightMethod,{slamInitialHeading:true});
      assert.equal(truth.v1InitialHeadingRad,undefined);
      const keys=['t','configs'];
      if(rightMethod==='spline-slam-range')keys.push('slamDirectRanges');
      if(t===1)keys.push(rightMethod==='spline-slam-range'?'slamAnchorStart':'slamKnownStarts');
      assert.deepEqual(Object.keys(rx).sort(),keys.sort());
      for(const c of rx.configs)assert.deepEqual(Object.keys(c).sort(),['i','j','paths']);
    }
  }
});
