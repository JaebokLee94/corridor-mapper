// Two symmetric scale matrices in m². The Student-t heads describe the
// relative reliability of position and propagated motion, not independent
// measurements or calibrated confidence intervals.
function scales(v,k){
  const sd=x=>Math.exp(Math.min(3,Math.max(-3.5,x)));
  const x=sd(v[k]),y=sd(v[k+1]);
  return [x*x,.92*Math.tanh(v[k+2])*x*y,y*y];
}

// v = [absolute correction (2), angular arc, step correction (2),
//      position scales (3), propagated step scales (3)].
// Equal-weight covariance intersection. For absolute estimate a (R) and
// propagated b (Q), solve g = a + R(R+Q)^(-1)(b-a) in the world frame.
export function fuseMotion(v,previous){
  const [r,s,t]=scales(v,5),[u,w,z]=scales(v,8);
  const A=r+u,B=s+w,C=t+z,det=A*C-B*B;
  const dx=previous[0]+v[3]-v[0],dy=previous[1]+v[4]-v[1];
  const x=(C*dx-B*dy)/det,y=(A*dy-B*dx)/det;
  return [v[0]+r*x+s*y,v[1]+s*x+t*y,v[2]];
}
