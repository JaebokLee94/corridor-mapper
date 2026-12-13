// Prefix-only linearized bistatic model. Each row contains N reported XY
// positions and E shortest positive observed paths [i,j,length,count] (m).
// Estimate 2 m wall knots, fleet centre x,y offsets and rotation arc r*theta
// at 10-step knots. The initial pose correction is zero. O(T*(N+E)*G+M^3)
// time, O(N*G+M^2+T*E) space, G=201, M=51+3*ceil((T-1)/10).
const W=51,G=201;
const zeros=k=>new Float64Array(k);
const sq=x=>x*x;
export function heights(lines){
  const h=zeros(G).fill(NaN);
  for(const line of lines)for(let i=1;i<line.length;i++){
    const [a,b]=line[i-1],[c,d]=line[i];
    if(c>a)for(let k=Math.max(0,Math.ceil(2*a));k<G&&k<=2*c;k++)h[k]=b+(d-b)*(.5*k-a)/(c-a);
  }
  return h;
}
export function frame(p){
  let x=0,y=0,r=0;
  for(const [a,b] of p){x+=a;y+=b;}
  x/=p.length;y/=p.length;
  for(const [a,b] of p)r+=sq(a-x)+sq(b-y);
  return [x,y,Math.max(1,Math.sqrt(r/p.length))];
}
// Ordered Cholesky on H+P with columns [height,rotation,translation].
// Eliminating heights first gives S=Hpp-Hpw(Hww+Pw)^-1 Hwp. Damping
// on an eigenmode of the prior-whitened S gives gain lambda/(1+lambda).
// Diag of inverse is a regularized sensitivity proxy, not a calibrated covariance.
export function solve(A,b,m,information=false){
  const z=b.slice(),L=A.slice(),diag=zeros(m);
  for(let i=0;i<m;i++){
    let a=i*m;
    for(let j=0;j<i;j++){
      let q=L[a+j];
      for(let k=0;k<j;k++)q-=L[a+k]*L[j*m+k];
      L[a+j]=q/L[j*m+j];
      z[i]-=L[a+j]*z[j];
    }
    let d=L[a+i];
    for(let k=0;k<i;k++)d-=sq(L[a+k]);
    if(!(d>0))throw RangeError('Nonpositive profile pivot');
    L[a+i]=Math.sqrt(d);z[i]/=L[a+i];
  }
  for(let j=m-1;j>=0;j--){
    for(let k=j+1;k<m;k++)z[j]-=L[k*m+j]*z[k];
    z[j]/=L[j*m+j];
  }
  if(information){
    const B=zeros(m*m);
    for(let j=0;j<m;j++)for(let i=j;i<m;i++){
      let v=Number(i===j);
      for(let k=j;k<i;k++)v-=L[i*m+k]*B[k*m+j];
      B[i*m+j]=v/L[i*m+i];
      diag[j]+=sq(B[i*m+j]);
    }
  }
  return {z,diag};
}
function block(A,b,m,start,n){
  const B=zeros(n*n);
  for(let j=0;j<n;j++)for(let k=0;k<n;k++)B[j*n+k]=A[(start+j)*m+start+k];
  return solve(B,b.slice(start,start+n),n);
}
const lerp=(a,b,s)=>a+(b-a)*s;
function at(z,start,t){
  const s=t/10,k=Math.floor(s);
  const a=k===0?0:z[start+k-1];
  return k===s?a:lerp(a,z[start+k],s-k);
}
export function profile(rows,lines,direct,needMap=true){
  const T=rows.length,N=rows[0].poses.length,K=Math.ceil((T-1)/10),M=W+3*K;
  const h=heights(lines),H=zeros(M*M),b=zeros(M);
  const range=Array.from({length:N},()=>zeros(G));
  const index=new Int32Array(8),J=zeros(8);
  const votes=Array.from({length:101},()=>zeros(13)),hits=[];
  // One height prior per physical knot across all observations. The 10-step
  // displacement and arc penalties are smoothness assumptions, not odometry.
  for(let i=0;i<M;i++){
    const height=i<W,yaw=!height&&i<W+K;
    H[i*M+i]=height?1:yaw?4:i<W+2*K?.16:.6;
    const w=height?1.4:yaw?2:.8;
    if(height?i>0:(i-W)%K>0){
      H[i*M+i]+=w;H[(i-1)*M+i-1]+=w;H[i*M+i-1]-=w;H[(i-1)*M+i]-=w;
    }else if(!height)H[i*M+i]+=w;
  }
  // Fractional pair weights keep many ranges from the same snapshot
  // from dominating the fit. Bounded influence for an ambiguous contact.
  const base=2/(N*(N-1)*.16);
  for(let t=0;t<T;t++){
    const {poses:p,edges}=rows[t],[cx,cy,radius]=frame(p);
    for(let i=0;i<N;i++)for(let k=0;k<G;k++)
      range[i][k]=Math.sqrt(sq(p[i][0]-k*.5)+sq(p[i][1]-h[k]));
    for(const [i,j,d,count] of edges){
      const a=range[i],c=range[j];
      let k=-1,best=Infinity,l=a[0]+c[0],mid=a[1]+c[1];
      for(let g=1;g<G-1;g++){
        const right=a[g+1]+c[g+1];
        if(mid<=l&&mid<=right&&mid<best){best=mid;k=g;}
        l=mid;mid=right;
      }
      if(k<0||Math.min(a[k],c[k])<1e-6)continue;
      // Project the common gradient onto the smooth wall normal at the
      // interior contact. A straight wall has exactly zero tangential score.
      const u=(p[i][0]-.5*k)/a[k],v=(p[i][1]-h[k])/a[k];
      const U=(p[j][0]-.5*k)/c[k],V=(p[j][1]-h[k])/c[k];
      const slope=h[k+1]-h[k-1],gy=(v+V-slope*(u+U))/(1+slope*slope),gx=-slope*gy;
      const ga=((p[i][0]-cx)*v-(p[i][1]-cy)*u+(p[j][0]-cx)*V-(p[j][1]-cy)*U)/radius;
      const e=d-best,w=base/(1+sq(e/.8));
      const h0=Math.floor(k/4),q=k/4-h0,t0=Math.floor(t/10),f=t/10-t0;
      let n=0;
      index[n]=h0;J[n++]=-gy*(1-q);
      if(q){index[n]=h0+1;J[n++]=-gy*q;}
      for(let j=0;j<3;j++){
        const g=j===0?ga:j===1?gx:gy;
        const k=W+j*K+t0;
        if(t0){index[n]=k-1;J[n++]=g*(1-f);}
        if(f){index[n]=k;J[n++]=g*f;}
      }
      for(let j=0;j<n;j++){
        const ix=index[j],a=w*J[j];
        b[ix]+=a*e;
        for(let l=0;l<n;l++)H[ix*M+index[l]]+=a*J[l];
      }
      if(needMap){
        const x=Math.round(k/2),s=votes[x];
        s[0]+=w;s[1]+=w*e;s[2]+=w*Math.abs(e);s[3]+=w*gx;s[4]+=w*gy;
        s[5]+=w*gx*e;s[6]+=w*gy*e;s[7]+=w*gx*gx;s[8]+=w*ga*ga;
        s[9]+=w*t/100;s[10]+=w*t*t/10000;s[11]+=w*count;s[12]+=base;
        hits.push([x,t,w,gx,gy,ga,e]);
      }
    }
  }
  const {z,diag}=solve(H,b,M,needMap),fixed=block(H,b,M,W,3*K).z;
  const atEnd=(s,a)=>[at(s,a+K,T-1),at(s,a+2*K,T-1),at(s,a,T-1)];
  const out={move:atEnd(z,W),fixed:atEnd(fixed,0)};
  if(!needMap)return out;
  const pinned=block(H,b,M,0,W).z;
  const motion=Array.from({length:101},()=>zeros(8));
  for(const [x,t,w,gx,gy,ga,e] of hits){
    const s=motion[x],dx=at(z,W+K,t),dy=at(z,W+2*K,t),da=at(z,W,t);
    const pred=gx*dx+gy*dy+ga*da;
    s[0]+=w*dx;s[1]+=w*dy;s[2]+=w*da;s[3]+=w*pred;s[4]+=w*pred*e;
    s[5]+=w*(gx*at(fixed,K,t)+gy*at(fixed,2*K,t)+ga*at(fixed,0,t));
    s[6]+=w*at(diag,W+K,t);s[7]+=w*at(diag,W+2*K,t);
  }
  function col(x){
    const k=Math.floor(x/2),interp=a=>x%2?.5*(a[k]+a[k+1]):a[k];
    const y=h[2*x],valid=Number.isFinite(y),val=a=>Number.isFinite(a)?a:y;
    const v=votes[x],s=motion[x],mass=v[0]||1;
    const slope=(r)=>(val(h[2*x+2*r])-val(h[2*x-2*r]))/(2*r);
    const a=[+valid,valid?y:0,N===10?1:0,+direct,x/100,T/100,
      valid?slope(1):0,valid?slope(4):0,valid?val(h[2*x-2])+val(h[2*x+2])-2*y:0,
      Math.log1p(v[0]),...v.slice(1,12).map(y=>y/mass),Math.log1p(v[12]),
      interp(pinned),interp(z),interp(diag),...s.map(y=>y/mass)];
    return a;
  }
  out.columns=Array.from({length:101},(_,x)=>col(x));
  return out;
}
