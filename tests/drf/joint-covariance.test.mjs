import test from 'node:test';
import assert from 'node:assert/strict';
import {rangeSystem} from '../../drf/upper-trained/general/formation/jointcov/ranges.mjs';
import {mapStep, move} from '../../drf/upper-trained/general/formation/jointcov/coupled.mjs';

const close=(x,y)=>assert.ok(Math.abs(x-y)<1e-10,`${x} != ${y}`);
const poses=[[3,0],[5,0],[4,0]];

test('a single flat-wall echo splits its innovation across height, centre and noise',()=>{
  // Midpoint and centroid at x=4. Specular path via (4,10), so J=[g,-g]
  // on height knot 2 and final y, and there is no rotation or x sensitivity.
  const range=2*Math.sqrt(101),e=.4,g=20/Math.sqrt(101),R=.16*3*(1+(e/.8)**2);
  const rows=Array.from({length:10},()=>({poses,edges:[]}));
  rows[9].edges.push([0,1,range+e]);
  const {H,b,votes}=rangeSystem(rows,[[[0,10],[100,10]]]);
  assert.ok(votes.every(v=>v.every(Number.isFinite)));
  assert.ok(b.every((v,i)=>i===2||i===65||Math.abs(v)<1e-12));
  close(b[2],g*e/R);close(b[65],-g*e/R);
  for(const rho of [-.6,0,.6]){
    // Exact inverse of the correlated 2x2 prior with unit marginal variances.
    const Q=Array.from({length:66},(_,i)=>Array.from({length:66},(_,j)=>Number(i===j)));
    Q[2][2]=Q[65][65]=1/(1-rho*rho);
    Q[2][65]=Q[65][2]=-rho*Q[2][2];
    const {z,diag}=mapStep(H,b,Q,1,null,null,true);
    const k=g*(1-rho),S=R+2*g*k;
    close(z[2],k*e/S);close(z[65],-k*e/S);
    close(diag[2],1-k*k/S);close(diag[65],diag[2]);
    close(g*(z[2]-z[65])+R*e/S,e);
  }
});

test('the forward projection preserves every pair distance',()=>{
  const q=move(poses,-3,.2,.8,poses);
  q.forEach(([x,y],i)=>{
    assert.ok(x>poses[i][0]);
    for(let j=0;j<i;j++)close(Math.hypot(x-q[j][0],y-q[j][1]),Math.abs(poses[i][0]-poses[j][0]));
  });
});
