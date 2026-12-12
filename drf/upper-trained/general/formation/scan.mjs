// Prefix-map registration, metres/radians. No label or map provenance input.
// Nine translated starts, median first-return height initialization, then
// two robust damped Gauss-Newton steps. O(9*4*(NG+P*G*E)) work, O(NG+PE)
// temporary storage, N vehicles, P pairs, G grid samples, E echoes/pair.
// Results: dx,dy,yaw, matched fraction, inlier RMS (m), shortest score,
// directional diversity, hypothesis SD x,y,yaw, peak mass, entropy/log(9).
// Directional model also uses the yaw-marginalized translation information
// (xx,xy,yy), three cross-moments and the diversity-weighted x shift.
const clamp=(a,r)=>Math.max(-r,Math.min(r,a));
function grid(lines){
  const xs=[],ys=[];
  // Only interpolate within each contiguous polyline. NaNs split runs.
  for(const line of lines){
    if(line.length<2)continue;
    xs.push(NaN);ys.push(NaN);
    let next=line[0][0];
    for(let k=1;k<line.length;k++){
      const [a,h]=line[k-1],[b,g]=line[k];
      if(!(b>a))continue;
      next=Math.max(next,a);
      for(;next<=b;next+=.5){xs.push(next);ys.push(h+(next-a)*(g-h)/(b-a));}
    }
  }
  return [Float64Array.from(xs),Float64Array.from(ys)];
}
export function scan(poses,echoes,lines,directional=false){
  const empty=()=>Array(directional?19:12).fill(0);
  if(!lines?.length || !poses?.length)return empty();
  const n=poses.length,edges=[];
  let cx=0,cy=0,total=0;
  for(let i=0,k=0;i<n;i++){
    const p=poses[i];
    if(!p || !Number.isFinite(p[0]+p[1]))return empty();
    cx+=p[0]/n;cy+=p[1]/n;
    for(let j=i+1;j<n;j++,k++){
      const obs=(echoes[k]??[]).filter(d=>Number.isFinite(d)&&d>0).sort((a,b)=>a-b);
      if(obs.length){edges.push([i,j,obs]);total+=obs.length;}
    }
  }
  if(edges.length<2)return empty();
  const [X,Y]=grid(lines),G=X.length;
  if(G<7)return empty();
  const u=poses.map(p=>p[0]-cx),v=poses.map(p=>p[1]-cy);
  const radius=Math.max(2,Math.sqrt(u.reduce((s,a,k)=>s+a*a+v[k]*v[k],0)/n));
  const px=new Float64Array(n),py=new Float64Array(n);
  const ray=poses.map(()=>new Float64Array(G));
  const roots=new Int32Array(G),length=new Float64Array(G);
  const starts=[],norm=2/(n-1);
  for(let start=-12;start<=12;start+=3){
    let dx=start,dy=0,yaw=0;
    for(let pass=-1;pass<=2;pass++){
      const c=Math.cos(yaw),s=Math.sin(yaw),heights=[];
      for(let i=0;i<n;i++){
        const a=px[i]=cx+dx+c*u[i]-s*v[i],b=py[i]=cy+dy+s*u[i]+c*v[i],r=ray[i];
        for(let k=0;k<G;k++){
          const x=X[k]-a,y=Y[k]-b;
          r[k]=y>.05?Math.sqrt(x*x+y*y):Infinity;
        }
      }
      let xx=0,xy=0,xz=0,yy=0,yz=0,zz=0,bx=0,by=0,bz=0;
      let explained=0,short=0,matched=0,pairs=0,err=0;
      for(const [i,j,obs] of edges){
        const a=ray[i],b=ray[j];
        let count=0,best=Infinity,first=-1,left=Infinity,mid=Infinity;
        for(let k=0;k<G;k++){
          const right=a[k]+b[k];
          if(Number.isFinite(left+mid+right) && (mid-left)*(mid-right)>=0 && (left!==mid||right!==mid)){
            if(mid<=left && mid<=right && mid<best){best=mid;first=count;}
            roots[count]=k-1;length[count++]=mid;
          }
          left=mid;mid=right;
        }
        if(first<0)continue;
        if(pass<0){
          const k=roots[first],gy=(Y[k]-py[i])/a[k]+(Y[k]-py[j])/b[k];
          if(gy>.6)heights.push((best-obs[0])/gy);
          continue;
        }
        short+=1/(1+((best-obs[0])/.7)**2);
        let found=false;
        for(let m=0;m<obs.length;m++){
          let at=-1,diff=pass===2?1.8:3.2;
          for(let h=0;h<count;h++){
            const d=Math.abs(obs[m]-length[h]);
            if(d<diff){diff=d;at=h;}
          }
          if(at<0)continue;
          const k=roots[at],e=obs[m]-length[at];
          length[at]=Infinity; // a stationary path can explain at most one echo
          const ax=(px[i]-X[k])/a[k],ay=(py[i]-Y[k])/a[k];
          const hx=(px[j]-X[k])/b[k],hy=(py[j]-Y[k])/b[k];
          const x=ax+hx,y=ay+hy;
          const z=((px[i]-cx-dx)*ay-(py[i]-cy-dy)*ax+(px[j]-cx-dx)*hy-(py[j]-cy-dy)*hx)/radius;
          const quality=1/(1+(e/.65)**2),w=norm*quality/obs.length;
          xx+=w*x*x;xy+=w*x*y;xz+=w*x*z;yy+=w*y*y;yz+=w*y*z;zz+=w*z*z;
          bx+=w*x*e;by+=w*y*e;bz+=w*z*e;
          explained+=quality;matched++;err+=e*e;found=true;
        }
        if(found)pairs++;
      }
      if(pass<0){
        if(heights.length<2)break;
        heights.sort((a,b)=>a-b);
        dy=clamp((heights[(heights.length-1)>>1]+heights[heights.length>>1])/2,5);
        continue;
      }
      if(pairs<2)break;
      if(pass===2){
        const diverse=Math.max(0,4*(xx*yy-xy*xy)/((xx+yy)**2+1e-16));
        const fit=short/edges.length,frac=matched/total;
        const score=8*explained/total+4*fit+2*frac+.6*diverse
          -.5*((dx/8)**2+(dy/3)**2+(yaw/.22)**2);
        // Eliminate the unknown yaw by a Schur complement. This
        // expresses local sensitivity, not an absolute position covariance.
        const a=zz>1e-10?1/zz:0;
        const H=[xx-xz*xz*a,xy-xz*yz*a,yy-yz*yz*a];
        starts.push({score,H,values:[dx,dy,yaw,frac,Math.sqrt(err/matched),fit,diverse]});
        break;
      }
      // Ridge on incremental motion. Preserve weakly constrained directions.
      xx+=.16;yy+=.32;zz+=.48;
      const A=yy*zz-yz*yz,B=xz*yz-xy*zz,C=xy*yz-xz*yy;
      const D=xx*zz-xz*xz,E=xy*xz-xx*yz,F=xx*yy-xy*xy;
      const det=xx*A+xy*B+xz*C;
      dx+=clamp((A*bx+B*by+C*bz)/det,1.7);
      dy=clamp(dy+clamp((B*bx+D*by+E*bz)/det,1.2),6);
      yaw=clamp(yaw+clamp((C*bx+E*by+F*bz)/det/radius,.13),.26);
    }
  }
  if(!starts.length)return empty();
  const max=Math.max(...starts.map(a=>a.score)),out=empty();
  let mass=0;
  for(const a of starts)mass+=a.w=Math.exp(a.score-max);
  for(const {w,values} of starts){
    const p=w/mass;
    for(let k=0;k<7;k++)out[k]+=p*values[k];
    out[10]=Math.max(out[10],p);out[11]-=p*Math.log(p)/Math.log(9);
  }
  for(const {w,values,H} of starts){
    const p=w/mass;
    for(let k=0;k<3;k++)out[7+k]+=p*(values[k]-out[k])**2;
    if(!directional)continue;
    for(let k=0;k<3;k++)out[12+k]+=p*H[k];
    out[15]+=p*(values[0]-out[0])*(values[1]-out[1]);
    // Signed cross terms couple the shift of the fleet and its heading.
    out[16]+=p*(values[0]-out[0])*(values[2]-out[2]);
    out[17]+=p*(values[1]-out[1])*(values[2]-out[2]);
    out[18]+=p*values[6]*values[0];
  }
  for(let k=7;k<=9;k++)out[k]=Math.sqrt(out[k]);
  // A restricted field of view can remove starts asymmetrically even on
  // a flat wall. Do not infer tangent translation from missing map coverage.
  out[0]*=out[6]/(out[6]+.005);
  return out;
}
