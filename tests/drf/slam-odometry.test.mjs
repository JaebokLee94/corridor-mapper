import test from 'node:test';
import assert from 'node:assert/strict';
import {SlamOdometry} from '../../drf/slam-odometry.mjs';

test('causal position filter exactly preserves affine motion for every prefix including after its window fills', () => {
  const filter=new SlamOdometry(.3);
  const moves=[[0,0],[0,0]];
  for(let t=0;t<30;t++) {
    moves[0][0]=2*t; moves[0][1]=-.25*t; moves[1][0]=-t;
    const filtered=filter.step(moves);
    filtered.forEach((p,i)=>p.forEach((v,k)=>assert.ok(Math.abs(v-moves[i][k])<1e-11)));
  }
});

test('surveyed-start filter cancels a single early measurement error and keeps noise-free displacements exact', () => {
  const clean=new SlamOdometry(0), noisy=new SlamOdometry(.3);
  for(let t=0;t<10;t++){
    const moves=[[t===0?0:t-1,t===0?0:2-t]];
    assert.deepEqual(clean.step(moves),moves);
    const [p]=noisy.step(moves);
    if(t===9) {
      // For L=6 the endpoint at the first reading has weight 11/21. A single
      // +1 m initial error therefore contributes -11/21 m to the displacement.
      assert.ok(Math.abs(p[0]-(9-11/21))<1e-12);
      assert.ok(Math.abs(p[1]-(-9+22/21))<1e-12);
    }
  }
});
