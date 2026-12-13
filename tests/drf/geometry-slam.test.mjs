import assert from 'node:assert/strict';
import test from 'node:test';
import {staticClearances,makeGeometrySlam} from '../../drf/geometry-slam.mjs';
import {readEchoLinks} from '../../drf/slam-echo-only.mjs';

// Independent planar reference. Nearest wall distances are y_wall - y_i.
const starts=[[1,3],[8,7],[5,11],[10,4],[3,9]];
function scene(top,points=starts) {
  const configs=[],ranges=[];
  for(let i=0;i<points.length;i++)for(let j=i+1;j<points.length;j++){
    const [x,y]=points[i],[u,v]=points[j];
    configs.push({i:i+1,j:j+1,paths:[{dHat:Math.hypot(x-u,2*top-y-v)}]});
    ranges.push({i,j,dHat:Math.hypot(x-u,y-v)});
  }
  return {configs,ranges};
}

test('wall-distance graph is equivariant to sensor permutations and independent of pair order',()=>{
  const {configs,ranges}=scene(24),links=readEchoLinks(configs,5),perm=[4,0,2,1,3];
  const rename=({i,j,...rest})=>({i:perm[i],j:perm[j],...rest});
  for(const d of [[],ranges]){
    const a=staticClearances(5,links,d,.4);
    const b=staticClearances(5,links.map(rename).reverse(),d.map(rename).reverse(),.4);
    for(const [i,{h,scale}] of a.entries()){
      assert(scale>0 && Math.abs(h-(24-starts[i][1]))<3);
      assert(Math.abs(h-b[perm[i]].h)<1e-10);
      assert(Math.abs(scale-b[perm[i]].scale)<1e-10);
    }
  }
  assert.notDeepEqual(staticClearances(5,links,[],.4),staticClearances(5,links,ranges,.4));
  assert.deepEqual(staticClearances(5,[],ranges,.4),Array(5).fill(null));
});

test('shorter paths move sensors toward the declared wall and a missing graph cannot create motion',()=>{
  for(const side of ['upper','lower']){
    const model=makeGeometrySlam({rightMethod:'spline-slam',vehicles:2,sigmaD:.4,wallSide:side,snapshots:3});
    const p=[[0,0],[1,0]];
    const step=(t,top)=>model.step({t,...(t===1?{slamKnownStarts:p}:{}),configs:top?scene(top,p).configs:[]});
    step(1,16);
    const obs=step(2,14);
    assert.equal(obs.poseEvidence.clearanceUpdates,2);
    assert.equal(obs.poseEvidence.priorOnly,false);
    assert(!obs.poseEvidence.matchedEchoes);
    for(const [i,[x,y]] of obs.estimatedPoses.entries()){
      assert.equal(x,p[i][0]);
      assert(side==='upper'?y>0:y<0);
    }
    const empty=step(3,0);
    assert.deepEqual(empty.estimatedPoses,obs.estimatedPoses);
    assert(empty.poseEvidence.priorOnly);
  }
});

test('a sparse first packet can initialize a wall later without another pose survey',()=>{
  const model=makeGeometrySlam({rightMethod:'spline-slam',vehicles:5,sigmaD:.4,wallSide:'upper',snapshots:3});
  const {configs}=scene(24);
  const first=model.step({t:1,slamKnownStarts:starts,configs:configs.slice(0,1)});
  assert(!first.curves.length);
  const next=model.step({t:2,configs});
  assert(next.mapUpdated&&next.curves.length);
  assert.deepEqual(next.knownStartsWorld,starts);
});

import {wallMatcher} from '../../drf/wall-matching.mjs';

test('causal wall matching recovers the observable normal shift and preserves the shape',()=>{
  const truth=[[0,4],[7,6],[14,2]],wallY=22;
  const links=readEchoLinks(scene(wallY,truth).configs,3);
  const reg=wallMatcher(.4);
  assert.deepEqual(reg.register(truth,links),truth);
  const dy=1.5,shifted=truth.map(([x,y])=>[x,y+dy]);
  const fitted=reg.register(shifted,links);
  const d=(a,b)=>Math.hypot(a[0]-b[0],a[1]-b[1]);
  for(let i=0;i<3;i++){
    assert(Math.abs(fitted[i][1]-truth[i][1])<dy/2);
    for(let j=0;j<i;j++)assert(Math.abs(d(fitted[i],fitted[j])-d(truth[i],truth[j]))<1e-10);
  }
  // A global translation along a flat reflector produces exactly the same links.
  const along=truth.map(([x,y])=>[x+5,y]);
  assert.deepEqual(readEchoLinks(scene(wallY,along).configs,3),links);
  const frozen=reg.curves();
  for(let i=0;i<4;i++)assert.deepEqual(reg.register(shifted,[]),shifted);
  assert.deepEqual(reg.curves(),frozen);
  assert.deepEqual(reg.register(shifted,links),shifted);
});
