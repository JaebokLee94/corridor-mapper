import test from 'node:test';
import assert from 'node:assert/strict';
import {pausedTracks} from '../../drf/ap-drive.mjs';
import {simulatorPageSettings} from '../../drf/experiment-settings.mjs';
import {createSceneGeometry,truePoses} from '../../drf/scenario.mjs';
import {evaluateWall} from '../../drf/wall.mjs';
import {apStops} from '../../drf/free-route.mjs?v=20261213-relay';

// Distance from the origin to a segment in the pair's relative frame.
function separation([x,y],[X,Y],[a,b],[A,B]){
  const u=x-a,v=y-b,s=X-A,t=Y-B,h=Math.hypot(u,v),k=Math.hypot(s,t);
  return u*s+v*t<Math.min(h*h,k*k) && (u!==s||v!==t)
    ? Math.abs(u*t-v*s)/Math.hypot(s-u,t-v) : Math.min(h,k);
}

test('stops freeze individual clocks and do not change earlier or unimpeded steps',()=>{
  const roof=Array(80).fill(10);
  const tracks=[0,4].map(y=>[1,3,4,7,8,9].map(x=>[x,y]));
  const old=structuredClone(tracks);
  const result=pausedTracks(tracks,[[],[0],[0],[],[1]],roof);
  assert.deepEqual(result[0].map(p=>p[0]),[1,1,1,3,4,7]);
  assert.deepEqual(result[1].map(p=>p[0]),[1,3,4,7,7,8]);
  result[0][0][0]=0;
  assert.deepEqual(tracks,old);
});

test('a stopped leader propagates waits through the queue and releases it',()=>{
  const tracks=[1,3,5].map(x=>[[x,0],[x+2,0],[x+4,0]]);
  const result=pausedTracks(tracks,[[],[2]],Array(80).fill(5));
  assert.deepEqual(result,tracks.map(([a,b])=>[a,a,b]));
});

test('a segment crossing a stopped car yields, then steers away from a low roof',()=>{
  const tracks=[[[1,0],[5,0],[9,0]],[[3,0],[3,-4],[3,-8]]];
  const [a,b]=pausedTracks(tracks,[[],[1],[1]],Array(80).fill(1.05));
  assert.deepEqual(a[1],a[0]);
  assert(a[2][1]<0 && a[2][0]>a[1][0]);
  assert(separation(a[1],a[2],b[1],b[2])>=1.2);
});

test('mobile AP holds, swept separation, speed and roof clearance on both random profiles',()=>{
  for(const vehicles of [3,10])for(const speedProfile of ['native','variable']){
    const input=simulatorPageSettings({scene:'layered',wallSide:'upper',route:'free',rightMethod:'spline-slam',
      slamVariant:'geometry',vehicles,speedProfile,snapshots:100,apMode:'mobile',seed:17,roughness:0,lambda0:0,resolution:.6});
    const {wallModel:m}=createSceneGeometry(input);
    let prev=truePoses(1,vehicles,m);
    for(let t=2;t<=100;t++){
      const next=truePoses(t,vehicles,m);
      for(const i of apStops(m,t))assert.deepEqual(next[i],prev[i]);
      for(const [i,[x,y]] of next.entries()){
        assert(x>=prev[i][0] && x<=99.4 && Math.abs(y)<=30);
        assert(Math.hypot(x-prev[i][0],y-prev[i][1])<=5+1e-10);
        for(let j=0;j<i;j++)assert(separation(prev[i],next[i],prev[j],next[j])>=1.2-1e-10);
      }
      for(const u of [0,.5,1])for(const [x,y] of truePoses(t-u,vehicles,m))
        for(const dx of [-.6,0,.6])assert(evaluateWall(m,x+dx,1).value-y>=1-1e-9);
      prev=next;
    }
  }
});
