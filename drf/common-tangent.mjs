// External supporting lines of two measured, nondegenerate ellipses in R².
// p={a:[x,y],b:[x,y]} are vehicle positions [m], r is total path length [m].
// For unit outward n, h=c·n+sqrt(n'Qn), contact=c+Qn/sqrt(n'Qn).
// Solve h0=h1 for all directions; use the original unsquared condition to
// discard internal common tangents. Degree four: bounded time and memory per pair.
const EPS = Number.EPSILON;

function ellipse(p, r) {
  const fx=(p.b[0]-p.a[0])/2, fy=(p.b[1]-p.a[1])/2, a=r/2;
  const focal=Math.hypot(fx,fy), b2=(a-focal)*(a+focal);
  if (!(b2>0 && a>0 && Number.isFinite(b2))) return null;
  return {cx:p.a[0]+fx,cy:p.a[1]+fy,fx,fy,a,b2,xx:b2+fx*fx,xy:fx*fy,yy:b2+fy*fy};
}

function poly(coeff,t) {
  let value=coeff[coeff.length-1];
  for (let k=coeff.length-2;k>=0;k--) value=value*t+coeff[k];
  return value;
}

// Isolate roots between derivative roots; endpoints/critical points include
// exact grazing contacts, even when the polynomial has no sign change.
function roots(coeff) {
  const scale=Math.max(...coeff.map(Math.abs));
  if (!(scale>0)) return [];
  const tol=32*EPS*scale;
  while (coeff.length>1 && Math.abs(coeff.at(-1))<EPS*scale) coeff.pop();
  if (coeff.length===1) return [];
  if (coeff.length===2) {
    const t=-coeff[0]/coeff[1];return t>=-1 && t<=1?[t]:[];
  }
  const div=roots(coeff.slice(1).map((v,i)=>v*(i+1)));
  const [c0,c1,c2,c3=0,c4=0]=coeff;
  const out=[];
  let left=-1, fleft=poly(coeff,left);
  if (Math.abs(fleft)<=tol) out.push(left);
  for (const right of [...div,1]) {
    const fright=poly(coeff,right);
    // Retain real sign changes even if the extremum lies within tolerance:
    // a shallow extremum may separate two nearby simple roots.
    if (fleft*fright<0) {
      let lo=left, hi=right;
      for (let k=0;k<47;k++) {
        const mid=(lo+hi)/2;
        const value=(((c4*mid+c3)*mid+c2)*mid+c1)*mid+c0;
        if ((value<0)===(fleft<0)) lo=mid;else hi=mid;
      }
      out.push((lo+hi)/2);
    }
    if (Math.abs(fright)<=tol) out.push(right);
    left=right;fleft=fright;
  }
  return out;
}

function supportRadius(e,nx,ny) {
  const d=e.fx*nx+e.fy*ny;
  return Math.sqrt(e.b2+d*d);
}
function contact(e,nx,ny,r) {
  const v=e.fx*nx+e.fy*ny;
  return [e.cx+(e.b2*nx+e.fx*v)/r,e.cy+(e.b2*ny+e.fy*v)/r];
}

export function commonTangents(p0,r0,p1,r1) {
  const e=ellipse(p0,r0), f=ellipse(p1,r1), out=[];
  if (!e || !f) { out.status='degenerate'; return out; }
  const dx=f.cx-e.cx, dy=f.cy-e.cy, distance=Math.hypot(dx,dy);
  // Difference of squares preserves small observed changes. Q = a²I - f_perp f_perp'.
  const da=(f.a-e.a)*(f.a+e.a);
  const xx=da-(f.fy-e.fy)*(f.fy+e.fy), yy=da-(f.fx-e.fx)*(f.fx+e.fx);
  const xy=(f.fx-e.fx)*f.fy+e.fx*(f.fy-e.fy);
  if (xx===0 && yy===0 && xy===0 && distance===0) { out.status='identical'; return out; }

  function add(nx,ny) {
    let re,rf;
    for (let iter=0;iter<=4;iter++) {
      re=supportRadius(e,nx,ny);rf=supportRadius(f,nx,ny);
      const q=(xx*nx+xy*ny)*nx+(xy*nx+yy*ny)*ny;
      const error=dx*nx+dy*ny+q/(re+rf);
      const magnitude=distance+(Math.abs(xx)+2*Math.abs(xy)+Math.abs(yy))/(re+rf);
      if (Math.abs(error)<=64*EPS*magnitude) break;
      if (iter===4) return;
      const qe=e.fx*nx+e.fy*ny, qf=f.fx*nx+f.fy*ny;
      const dsum=qe*(-e.fx*ny+e.fy*nx)/re+qf*(-f.fx*ny+f.fy*nx)/rf;
      const dq=2*((xy*nx+yy*ny)*nx-(xx*nx+xy*ny)*ny);
      const derivative=dy*nx-dx*ny+(dq-q*dsum/(re+rf))/(re+rf);
      const delta=error/derivative;
      if (!(Math.abs(delta)<1e-3)) return;
      const co=Math.cos(delta),si=Math.sin(delta);
      [nx,ny]=[nx*co+ny*si,ny*co-nx*si];
    }
    const candidate={normal:[nx,ny],previous:contact(e,nx,ny,re),current:contact(f,nx,ny,rf),slope:-nx/ny};
    for (let i=0;i<out.length;i++) {
      const prior=out[i], [px,py]=prior.normal;
      const gap=Math.hypot(px-nx,py-ny);
      if (gap<2e-11) return;
      if (gap>1e-5) continue;
      // At a double root, roundoff in the squared polynomial can mimic two
      // simple roots. Merge only if even the unsquared support at the midpoint
      // cannot resolve them; select the representative nearest stationary h1-h0.
      const norm=Math.hypot(px+nx,py+ny), ux=(px+nx)/norm,uy=(py+ny)/norm;
      const radii=supportRadius(e,ux,uy)+supportRadius(f,ux,uy);
      const error=dx*ux+dy*uy+((xx*ux+xy*uy)*ux+(xy*ux+yy*uy)*uy)/radii;
      if (Math.abs(error)>16*EPS*(distance+(Math.abs(xx)+2*Math.abs(xy)+Math.abs(yy))/radii)) continue;
      const derivative=t=>Math.abs((t.current[1]-t.previous[1])*t.normal[0]-(t.current[0]-t.previous[0])*t.normal[1]);
      if (derivative(candidate)<derivative(prior)) out[i]=candidate;
      return;
    }
    out.push(candidate);
  }
  if (xx===0 && yy===0 && xy===0) {
    add(-dy/distance,dx/distance);add(dy/distance,-dx/distance);
  } else {
    // Homogeneous polynomial for n=(1,t), obtained by squaring twice.
    // A reversed copy covers n=(t,1), including an exactly vertical normal.
    const a=xx-dx*dx,b=2*(xy-dx*dy),c=yy-dy*dy;
    const u=dx*dx,v=2*dx*dy,w=dy*dy,er=2*e.xy;
    const coeff = distance===0 ? [xx,2*xy,yy] : [
      a*a-4*u*e.xx,
      2*a*b-4*(u*er+v*e.xx),
      b*b+2*a*c-4*(u*e.yy+v*er+w*e.xx),
      2*b*c-4*(v*e.yy+w*er),
      c*c-4*w*e.yy
    ];
    for (const swap of [false,true]) {
      for (const t of roots(swap?coeff.slice().reverse():coeff.slice())) {
        const denom=Math.sqrt(1+t*t),nx=(swap?t:1)/denom,ny=(swap?1:t)/denom;
        add(nx,ny);add(-nx,-ny);
      }
    }
  }
  out.status=out.length?'valid':'none';
  return out;
}
