import test from 'node:test';
import assert from 'node:assert/strict';
import {GENERAL_FORWARD_FAMILIES,createGeneralForwardRoute,generalForwardFamily} from '../../drf/general-forward-route.mjs';
import {createTwoLayerWallModel,evaluateWall} from '../../drf/wall.mjs';

test('each general route has a repeatable collision-free fleet prefix and strictly positive x progress',()=>{
  const shapes=new Set(),speeds=new Set();
  for(const seed of [1,7,1515710366,4294967295]){
    const wall=createTwoLayerWallModel({L:100,wallSide:'upper',seed});
    assert.equal(createGeneralForwardRoute(seed,wall).family,generalForwardFamily(seed));
    for(const family of GENERAL_FORWARD_FAMILIES){
      const route=createGeneralForwardRoute(seed,wall,{family}),again=createGeneralForwardRoute(seed,wall,{family});
      assert.deepEqual(route.posesAt(17.5,3),again.posesAt(17.5,10).slice(0,3));
      const first=route.posesAt(0,10),near=route.posesAt(.0001,1)[0];
      assert.ok(Math.abs(Math.atan2(near[1]-first[0][1],near[0]-first[0][0])-route.headingRad)<1e-4);
      const shape=[],pace=[];let prev=first;
      for(let t=.5;t<=99;t+=.5){
        const pts=route.posesAt(t,10);
        assert.deepEqual(pts.slice(0,3),route.posesAt(t,3));
        pts.forEach(([x,y],i)=>{
          assert.ok(x>prev[i][0]);assert.ok(evaluateWall(wall,Math.min(100,x),1).value-y>=2);
          for(const [a,b] of pts.slice(0,i))assert.ok(Math.hypot(x-a,y-b)>=1.2);
        });
        if(t%9===0){shape.push(Math.round((pts[0][1]-first[0][1])*1000));pace.push(Math.round((pts[0][0]-prev[0][0])*1000));}
        prev=pts;
      }
      assert.ok(prev.every(([x])=>x>=94.5&&x<=105.5));
      assert.ok(route.minVehicleClearance>=2-1e-10);
      shapes.add(shape.join(','));speeds.add(pace.join(','));
    }
  }
  assert.equal(shapes.size,16);assert.equal(speeds.size,16);
});
