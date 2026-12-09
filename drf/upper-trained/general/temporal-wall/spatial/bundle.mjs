// Huber Gauss--Newton adjustment of a current wall estimate in metres. For each
// measured bistatic length, the shortest model path chooses a contact. The envelope
// theorem supplies its height derivative without differentiating the contact index.
// Only 26 uniformly spaced vertical corrections are fitted, with a neighbor penalty.
const K=26,step=4;
export function solveNormal(A,b){ const K=b.length;
 const x=Float64Array.from(b);
 for(let i=0;i<K;i++){
   for(let j=0;j<i;j++){const a=A[i*K+j];x[i]-=a*x[j];}
   const d=Math.sqrt(Math.max(1e-8,A[i*K+i]));A[i*K+i]=d;x[i]/=d;
   for(let k=i+1;k<K;k++){
      let v=A[k*K+i];for(let j=0;j<i;j++)v-=A[k*K+j]*A[i*K+j];A[k*K+i]=v/d;
      A[k*K+k]-=A[k*K+i]**2;
   }
 }
 for(let i=K-1;i>=0;i--){for(let j=i+1;j<K;j++)x[i]-=A[j*K+i]*x[j];x[i]/=A[i*K+i];}
 return x;
}
const clamp=(q,a,b)=>Math.max(a,Math.min(b,q));
function shiftAt(d,x){const u=clamp(x/step,0,K-1),i=Math.min(K-2,Math.floor(u)),s=u-i;return d[i]*(1-s)+d[i+1]*s;}
function profile(curves){
 const y=new Float64Array(101).fill(NaN);for(const line of curves)for(let j=1;j<line.length;j++){
  const [a,b]=[line[j-1],line[j]],dx=b[0]-a[0];if(!(dx>0))continue;
  for(let x=Math.max(0,Math.ceil(a[0]));x<=Math.min(100,Math.floor(b[0]));x++)y[x]=a[1]+(b[1]-a[1])*(x-a[0])/dx;
 }return y;
}
export class BundleWall {
 constructor(){this.rows=[];}
 observe(wire,poses) {
  if(!poses?.every(p=>p&&p.every(Number.isFinite)))return;
  const n=poses.length,thin=n>3?5:1;
  for(const {i,j,paths} of wire.configs){
   if((i*7+j+wire.t)%thin!==0)continue;
   const rs=paths.map(p=>p.dHat).filter(x=>x>0&&Number.isFinite(x)).sort((a,b)=>a-b);
   if(!rs.length)continue;
   this.rows.push([poses[i-1][0],poses[i-1][1],poses[j-1][0],poses[j-1][1],rs[0],rs[1]??rs[0],1/(n>3?3:1)]);
  }
 }
 adjust(native,multi=false){
  const y=profile(native),points=Array.from({length:101},(_,x)=>x).filter(x=>Number.isFinite(y[x]));
  const d=new Float64Array(K);
  if(points.length<5||this.rows.length<8)return d;
  const board=new Float64Array(101),lo=points[0],hi=points.at(-1);
  for(let it=0;it<5;it++) {
   const a=new Float64Array(K*K),g=new Float64Array(K);
   for(let k=0;k<K;k++){
    const prior=3;a[k*K+k]=prior;g[k]=-prior*d[k];
   }
   for(let k=1;k<K;k++){
    const w=9,gap=d[k]-d[k-1];
    a[k*K+k]+=w;a[(k-1)*K+k-1]+=w;a[k*K+k-1]-=w;
    g[k]-=w*gap;g[k-1]+=w*gap;
   }
   for(const x of points)board[x]=y[x]+shiftAt(d,x);
   for(const [ax,ay,bx,by,r,r2,baseWeight] of this.rows) {
    // Ignore contacts forced onto a cropped open tip: they do not certify the local wall normal.
    let best=Infinity,pos=-1,deriv=0;
    for(const x of points){
      const h=board[x],da=Math.sqrt((x-ax)**2+(h-ay)**2),db=Math.sqrt((x-bx)**2+(h-by)**2);
      if(da+db<best){best=da+db;pos=x;deriv=(h-ay)/Math.max(.1,da)+(h-by)/Math.max(.1,db);}
    }
    if(pos<=lo+1||pos>=hi-1||!Number.isFinite(y[pos-1])||!Number.isFinite(y[pos+1])||deriv<.3)continue;
    let target=r;if(multi&&Math.abs(best-r2)+1<Math.abs(best-r))target=r2;
    const e=best-target,w=baseWeight/Math.max(1,Math.abs(e)/1.3);
    const k=Math.min(K-2,Math.floor(pos/step)),s=pos/step-k,j0=deriv*(1-s),j1=deriv*s;
    a[k*K+k]+=w*j0*j0;a[(k+1)*K+k+1]+=w*j1*j1;a[(k+1)*K+k]+=w*j0*j1;
    g[k]-=w*e*j0;g[k+1]-=w*e*j1;
   }
   const delta=solveNormal(a,g);for(let k=0;k<K;k++)d[k]=clamp(d[k]+clamp(delta[k],-1,1),-6,6);
  }
  return d;
 }
 curves(native,d,gain){return native.map(seg=>seg.map(([x,y])=>[x,y+gain*shiftAt(d,x)]));}
}
