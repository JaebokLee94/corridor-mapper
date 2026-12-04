import assert from 'node:assert/strict';
import test from 'node:test';
import {ellipses,clusterMap} from '../../drf/range-recovery/ellipse-clusters.mjs';
import {ReportRefinement} from '../../drf/range-recovery/report-refinement.mjs';

test('ellipse votes are independent of pair order, endpoint order and order of reflected lengths',()=>{
 const poses=Array.from({length:10},(_,j)=>[j*1.5,j%2?1:-1]),configs=[];
 for(let i=1;i<=10;i++)for(let j=i+1;j<=10;j++)configs.push({i,j,paths:[{dHat:21+i},{dHat:19+j}]});
 const swapped=configs.toReversed().map(({i,j,paths})=>({i:j,j:i,paths:paths.toReversed()}));
 assert.deepEqual(ellipses(poses,configs),ellipses(poses,swapped));
});

test('the finite-wall update recovers a measured horizontal reflection and keeps the previous report through a missing packet',()=>{
 const line=[Array.from({length:25},(_,i)=>[i*.6-3,5.75])],scans=[];
 const method=new ReportRefinement({vehicles:3}),poses=[[0,1],[4,-1],[8,1]];
 for(let t=1;t<=20;t++){
  const p=poses.map(([x,y],i)=>[x+.2*t*(1+.1*i),y]),configs=[];
  for(let i=0;i<3;i++)for(let j=i+1;j<3;j++)configs.push({i:i+1,j:j+1,paths:[{dHat:Math.hypot(p[i][0]-p[j][0],10-p[i][1]-p[j][1])}]});
  scans.push(ellipses(p,configs));method.step({t,configs,...(t===1?{slamKnownStarts:p}:{})},{estimatedPoses:p,curves:[]});
 }
 const fitted=clusterMap(line,scans,{band:.55,radius:2.5,prior:.9,pseudo:3});
 assert.ok(fitted[0].filter(([x])=>x>=3&&x<=7).every(([,y])=>Math.abs(y-5)<.35));
 const empty={configs:[]},last=method.step({t:21,...empty},{estimatedPoses:poses,curves:line});
 const held=method.step({t:22,...empty},{estimatedPoses:poses.map(([x,y])=>[x+1,y+1]),curves:line});
 assert.deepEqual(held,last);
});

test('the echo-only report never reads a direct-range field, even when all echoes are missing',()=>{
  const poses=[[0,0],[3,0],[0,4]],curves=[[[-10,5],[10,5]]];
  const base={estimatedPoses:poses,curves};
  const guarded=new ReportRefinement({vehicles:3}),reference=new ReportRefinement({vehicles:3});
  for(let t=1;t<=5;t++){
    const paths=t===3?[]:[{dHat:Math.hypot(3,10)}];
    const wire={t,configs:[{i:1,j:2,paths}],...(t===1?{slamKnownStarts:poses}:{})};
    const trap={...wire,get slamDirectRanges(){throw new Error('direct range read in echo-only report');}};
    assert.deepEqual(guarded.step(trap,base),reference.step(wire,base));
  }
});
