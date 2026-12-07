import test from 'node:test';
import assert from 'node:assert/strict';
import {normalizeInput,createSceneGeometry,truePoses,nativeInitialV1Heading} from '../../drf/scenario.mjs';
import {evaluateWall} from '../../drf/wall.mjs';
import {truthCacheKey} from '../../drf/truth-cache.mjs';
import {experimentSettings,simulatorSettings} from '../../drf/experiment-settings.mjs';

test('new upper-wall runs share smoothly meandering forward paths across receivers and fleet prefixes',()=>{
  const starts=new Set(), lateralShapes=new Set();
  for(const seed of [1,7,7820,1515710366,0xffffffff]){
    const raw={scene:'paper-upper',wallSide:'upper',snapshots:100,vehicles:10,seed};
    const input=experimentSettings({...raw,rightMethod:'spline-slam-range'});
    const three=experimentSettings({...raw,vehicles:3,rightMethod:'spline-slam'});
    assert.equal(input.trajectory,'slam-upper-forward');
    assert.equal(three.trajectory,input.trajectory);
    assert.equal(input.slamInitialHeading,true);
    assert.equal(three.slamInitialHeading,undefined);
    const scene=createSceneGeometry(input),small=createSceneGeometry(three);
    const old=createSceneGeometry(normalizeInput({...raw,trajectory:'slam-curved'}));
    assert.deepEqual(scene.walls,old.walls);
    const at=t=>truePoses(t,10,scene.wallModel,input.trajectory);
    let previous=at(1);
    starts.add(JSON.stringify(previous[0]));
    const [x0,y0]=previous[0],[x1,y1]=at(1.00001)[0];
    const heading=nativeInitialV1Heading(scene.wallModel,x0,input.trajectory);
    assert.ok(Math.abs(heading-Math.atan2(y1-y0,x1-x0))<1e-6);
    const shape=[];
    for(let t=1.5;t<=100;t+=.5){
      const current=at(t);
      assert.deepEqual(current.slice(0,3),truePoses(t,3,small.wallModel,three.trajectory));
      for(const [i,[x,y]] of current.entries()){
        const dx=x-previous[i][0],dy=y-previous[i][1];
        assert.ok(dx>0 && Math.abs(dy/dx)<.64);
        assert.ok(x>=scene.cameraBounds[0] && x<=scene.cameraBounds[1] && y>=scene.cameraBounds[2] && y<=scene.cameraBounds[3]);
        assert.ok(evaluateWall(scene.wallModel,x,1).value-y>=2);
        for(const [ox,oy] of current.slice(0,i))assert.ok(Math.hypot(ox-x,oy-y)>=1.2);
      }
      if(t%10===0)shape.push(Math.round(100*(current[0][1]-y0)));
      previous=current;
    }
    lateralShapes.add(shape.toString());
  }
  assert.equal(starts.size,5);assert.equal(lateralShapes.size,5);
});

test('the shared mixed-direction link now runs every vehicle strictly left to right',()=>{
  const raw={scene:'paper-upper',wallSide:'upper',vehicles:3,snapshots:100,seed:470835832,
    sigmaM:9,deltaM:7,sigmaDGeometry:.79,deltaD:3,trajectory:'slam-upper-varied'};
  for(const rightMethod of ['spline-slam','spline-slam-range']){
    const input=experimentSettings({...raw,rightMethod});
    assert.deepEqual(input,experimentSettings({...raw,rightMethod,trajectory:'slam-upper-forward'}));
    assert.equal(input.trajectory,'slam-upper-forward');
    const {wallModel}=createSceneGeometry(input);
    let previous=truePoses(1,3,wallModel,input.trajectory);
    for(let t=2;t<=100;t++){
      const current=truePoses(t,3,wallModel,input.trajectory);
      assert.ok(current.every(([x],v)=>x>previous[v][0]));
      previous=current;
    }
  }
});

test('archived seeded forward drives reach the wall end while preserving starts, heading and formation',()=>{
  for(const seed of [1,7,470835832,1515710366,0xffffffff]){
    const raw={scene:'paper-upper',wallSide:'upper',snapshots:100,vehicles:10,seed,rightMethod:'spline-slam-range'};
    const input=experimentSettings({...raw,driveToWallEnd:true}),recorded=experimentSettings(raw);
    const g=createSceneGeometry(input),old=createSceneGeometry(recorded);
    const at=(model,t,v=10)=>truePoses(t,v,model,input.trajectory);
    assert.deepEqual(g.walls,old.walls);
    assert.deepEqual(at(g.wallModel,1),at(old.wallModel,1));
    assert.notEqual(truthCacheKey(input),truthCacheKey(recorded));
    const near0=at(g.wallModel,1.00001)[0],start=at(g.wallModel,1)[0];
    const heading=Math.atan2(near0[1]-start[1],near0[0]-start[0]);
    assert.ok(Math.abs(heading-nativeInitialV1Heading(g.wallModel,start[0],input.trajectory))<1e-6);
    const short=experimentSettings({...raw,driveToWallEnd:true,vehicles:3,snapshots:40,rightMethod:'spline-slam'});
    const prefix=createSceneGeometry(short);
    let previous=at(g.wallModel,1);
    for (let t=2;t<=100;t++) {
      const current=at(g.wallModel,t),baseline=at(old.wallModel,t),shift=current[0][0]-baseline[0][0];
      if(t<=40)assert.deepEqual(current.slice(0,3),at(prefix.wallModel,t,3));
      current.forEach(([x,y],v)=>{
        assert.ok(shift>0 && Math.abs(x-baseline[v][0]-shift)<1e-10);
        assert.equal(y,baseline[v][1]);
        assert.ok(x>previous[v][0] && x<=g.cameraBounds[1]+1e-10);
      });
      previous=current;
    }
    const end=previous.map(p=>p[0]);
    assert.ok(Math.abs((Math.max(...end)+Math.min(...end))/2-100)<1e-10);
    assert.ok(end.every(x=>x>=94-1e-10 && x<=106+1e-10));
  }
});
