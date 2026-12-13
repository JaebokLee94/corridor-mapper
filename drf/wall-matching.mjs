// A return r_ij defines an ellipse, with one tangent (n,c) per candidate
// unit normal n. Its signed offset c is the ellipse support function and
// u=dc/dθ is the tangential coordinate of the specular contact (metres).
// Fit each tangent by agreement with nearby contacts from *other* pairs.
// Work O(A K²), storage O(K), A angles, K retained measurements.
function extract(poses,links,sigma,sign){
  const rays=[];
  for(const {i,j,paths} of links){
    const [x,y]=poses[i],[X,Y]=poses[j],dx=x-X,dy=y-Y;
    const d2=dx*dx+dy*dy;
    for(const {dHat:r} of paths.slice(0,3)){
      if(r<=0||r*r<=d2)continue;
      rays.push({i,j,dx,dy,x:(x+X)/2,y:(y+Y)/2,b:r*r-d2,r,support:0});
    }
  }
  for(let k=-15;k<=15;k++){
    const angle=k*Math.PI/36,nx=sign*Math.sin(angle),ny=sign*Math.cos(angle);
    for(const p of rays){
      const dn=nx*p.dx+ny*p.dy,du=ny*p.dx-nx*p.dy,h=Math.sqrt(p.b+dn*dn);
      p.c=nx*p.x+ny*p.y+h/2;
      p.u=ny*p.x-nx*p.y+dn*du/(2*h);
    }
    for(const p of rays){
      let support=0,lastI=-1,lastJ=-1,best=0;
      for(const q of rays){
        if(p.i===q.i&&p.j===q.j)continue;
        if(lastI!==q.i||lastJ!==q.j){
          support+=best;best=0;lastI=q.i;lastJ=q.j;
        }
        const du=q.u-p.u,dc=q.c-p.c;
        if(Math.abs(du)>12||Math.abs(dc)>3*sigma)continue;
        best=Math.max(best,1/(1+(dc/sigma)**2+(du/5)**2));
      }
      support=(support+best)*Math.sqrt(Math.abs(ny));
      if(support>p.support){
        p.support=support;p.nx=nx;p.ny=ny;p.offset=p.c;
      }
    }
  }
  return rays.filter(r=>r.support>.5);
}

// Prior scan tangents predict current specular ranges. One-to-one matches
// within a sensor pair prevent a single reflection receiving several votes.
function match(poses,links,features,cx,cy,sigma){
  const n=poses.length,byPair=new Map(links.map(l=>[l.i*n+l.j,l.paths])),matches=[];
  for(const f of features){
    const {i,j,nx,ny,offset}=f,paths=byPair.get(i*n+j);
    if(!paths?.length)continue;
    const [x,y]=poses[i],[X,Y]=poses[j],ha=offset-nx*x-ny*y,hb=offset-nx*X-ny*Y;
    if(ha<=0||hb<=0)continue;
    const a=ny*(x-cx)-nx*(y-cy),b=ny*(X-cx)-nx*(Y-cy);
    const h=ha+hb,len=Math.hypot(a-b,h);
    // dL/d(tx,ty,θ), where θ rotates the current fleet about its centroid.
    const scale=-2*h/len,rot=((a-b)*(ha-hb)-h*(a+b))/len;
    const jac=[scale*nx,scale*ny,rot];
    for(const path of paths.slice(0,3)){
      const e=path.dHat-len;
      if(Math.abs(e)<3*Math.hypot(sigma,1.5*scale))matches.push({f,path,jac,e});
    }
  }
  matches.sort((a,b)=>Math.abs(a.e)-Math.abs(b.e));
  const used=new Set();
  return matches.filter(m=>{
    if(used.has(m.f)||used.has(m.path))return false;
    used.add(m.f);used.add(m.path);return true;
  });
}

// Two robust linearized least-squares passes. Damping on RMS displacement
// leaves null directions (e.g. translation along a single plane) unchanged.
function update(rows,sigma,radius2){
  let step=[0,0,0];
  for(let iter=0;iter<2;iter++){
    const mat=[[1/2.25,0,0,0],[0,1/2.25,0,0],[0,0,radius2/2.25,0]];
    for(const {jac,e,f} of rows){
      const r=e-jac[0]*step[0]-jac[1]*step[1]-jac[2]*step[2];
      const w=f.weight*f.support/(f.support+2)/(2*sigma*sigma+0.25*r*r);
      for(let i=0;i<3;i++){
        for(let j=0;j<3;j++)mat[i][j]+=w*jac[i]*jac[j];
        mat[i][3]+=w*jac[i]*e;
      }
    }
    for(let i=0;i<3;i++){
      const d=mat[i][i];
      for(let j=i;j<4;j++)mat[i][j]/=d;
      for(let k=0;k<3;k++)if(k!==i){
        const v=mat[k][i];
        for(let j=i;j<4;j++)mat[k][j]-=v*mat[i][j];
      }
    }
    step=mat.map(row=>row[3]);
  }
  return step;
}

// Persistent state contains four *past* scans only. Within a scan each
// measurement is matched once. Across scans normalize 1/lag per current
// path so seeing the same feature in four older scans does not quadruple its weight.
function registration(sigmaD){
  const sigma=Math.max(.1,sigmaD);
  const history=[];
  return (poses,links)=>{
    const n=poses.length,cx=poses.reduce((s,p)=>s+p[0],0)/n,cy=poses.reduce((s,p)=>s+p[1],0)/n;
    const rows=history.flatMap((prior,k)=>match(poses,links,prior,cx,cy,sigma).map(m=>({...m,lag:k+1})));
    const sums=new Map();
    for(const m of rows)sums.set(m.path,(sums.get(m.path)??0)+1/m.lag);
    for(const m of rows)m.f.weight=1/(m.lag*sums.get(m.path));
    let corrected=poses;
    if(rows.length>=2){
      const radius2=poses.reduce((s,[x,y])=>s+(x-cx)**2+(y-cy)**2,0)/n;
      const [dx,dy,angle]=update(rows,sigma,Math.max(4,radius2));
      const c=Math.cos(angle),s=Math.sin(angle);
      corrected=poses.map(([x,y])=>[cx+dx+c*(x-cx)-s*(y-cy),cy+dy+s*(x-cx)+c*(y-cy)]);
    }
    history.unshift(extract(corrected,links,sigma,1));
    if(history.length>4)history.pop();
    return corrected;
  };
}
// Wall = graph above sensors. A shortest reflected length r bounds the wall
// from below by the upper branch of the bistatic ellipse. Its shape matrix is
// ((r²-||a-b||²)I+(a-b)(a-b)^T)/4. Sample the common envelope in metres.
// O(KG) per scan for K links, G supported grid columns, no fixed world bounds.
const step=.5;
function profile(poses,links){
  const cells=new Map();
  for(const {i,j,paths} of links){
    const [x,y]=poses[i],[u,v]=poses[j],dx=x-u,dy=y-v;
    const r=paths[0]?.dHat,b=r*r-dy*dy,d=b-dx*dx;
    if(!(r>0&&d>0))continue;
    const mid=(x+u)/2,rx=Math.sqrt(b)/2,ry=r/2*Math.sqrt(d/b),s=dx*dy/b;
    const start=Math.ceil((mid-rx)/step),end=Math.floor((mid+rx)/step);
    // Bound work for a malformed or astronomically large range packet.
    if(!Number.isSafeInteger(start)||!Number.isSafeInteger(end)||end-start>4096)continue;
    for(let k=start;k<=end;k++){
      const z=k*step-mid,w=Math.sqrt(Math.max(0,1-(z/rx)**2));
      if(w<.2)continue;
      const h=(y+v)/2+s*z+ry*w;
      if(h>(cells.get(k)?.h??-Infinity))cells.set(k,{h,slope:s-ry*z/(rx*rx*w),i,j});
    }
  }
  // Extrapolation along an ellipse branch is poorly supported. Retain
  // neighbouring branches near a switch of the maximizing sensor pair.
  const out=[];
  for(const [k,a] of cells){
    if(Math.abs(a.slope)>1.5)continue;
    let nearest=Infinity;
    for(let q=1;q<=10;q++){
      for(const b of [cells.get(k+q),cells.get(k-q)])if(b&&(a.i!==b.i||a.j!==b.j))nearest=q;
      if(isFinite(nearest))break;
    }
    if(!isFinite(nearest))continue;
    out.push([k*step,a.h,1/(1+(nearest*step/3)**2)]);
  }
  return out.sort((a,b)=>a[0]-b[0]);
}


// Input: causal estimated world positions [V,2] (m) and zero-based pairs
// with sorted ranges. Output: rigidly corrected [V,2] and supported polylines.
// Never receive a route identifier, survey truth after t=1, heading or horizon.
// For K paths and G grid columns, work O(31 K² + KG + G log G), storage
// O(4K + G). Sufficient statistics preserve the sum over all previous scans.
export function wallMatcher(sigmaD=.4){
  const align=registration(sigmaD),bins=new Map();
  return {
    register(poses,links){
      const corrected=align(poses,links);
      for(const [x,y,w] of profile(corrected,links)){
        const v=bins.get(x)??[0,0];
        v[0]+=w*y;v[1]+=w;bins.set(x,v);
      }
      return corrected;
    },
    curves(){
      const curves=[];let last=-Infinity;
      for(const [x,[z,w]] of [...bins].sort((a,b)=>a[0]-b[0])){
        if(x-last>step)curves.push([]);
        curves.at(-1).push([x,z/w]);last=x;
      }
      return curves.filter(c=>c.length>=3);
    }
  };
}
