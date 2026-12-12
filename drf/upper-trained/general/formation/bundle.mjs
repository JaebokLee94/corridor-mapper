import {solveNormal} from '../temporal-wall/spatial/bundle.mjs?v=20261209-joint-direct';

// Prefix-only bundle adjustment. Input: fitted wall polylines in m, rows of
// N poses and P shortest echoes (i,j,range,count) at each of T times.
// Output: 101 vertical corrections (m) for applyFusion. Time-varying common
// translations are nuisance variables, not edits to previously issued poses.
// Three robust Gauss-Newton passes, O(T(N+P)G + M³) each, O(NG+M²) scratch.
// G=201, M=51+2ceil((T-1)/10). The first translation is fixed at zero.
export function bundleCorrection(lines,rows,n) {
  const G=201,K=Math.ceil((rows.length-1)/10),W=2*K,M=W+51;
  const y=new Float64Array(G).fill(NaN),h=new Float64Array(G);
  for(const line of lines)for(let i=1;i<line.length;i++){
    const [a,b]=line[i-1],[c,d]=line[i];
    if(c<=a)continue;
    for(let k=Math.max(0,Math.ceil(2*a));k<G&&k<=2*c;k++)y[k]=b+(d-b)*(.5*k-a)/(c-a);
  }
  const z=new Float64Array(M),prior=new Float64Array(M*M);
  // Unit scale on corrections, plus penalties on consecutive knot differences.
  for(let i=0;i<M;i++){
    prior[i*M+i]+=1;
    if(i===0||i===K||i===W)continue;
    const a=i*M+i,w=i<W?1.5:3;
    prior[a]+=w;prior[a-1]-=w;prior[a-M]-=w;prior[a-M-1]+=w;
  }
  function offset(u,base){
    const k=Math.floor(u),r=u-k,j=base+k;
    return (1-r)*(k===0&&base!==W?0:z[j])+(r?r*z[j+1]:0);
  }
  const ray=Array.from({length:n},()=>new Float64Array(G));
  const index=new Int32Array(6),jac=new Float64Array(6);
  const weight=2/(n*(n-1));
  for(let pass=0;pass<3;pass++){
    const H=prior.slice(),b=new Float64Array(M);
    for(let i=0;i<M;i++)for(let j=0;j<M;j++)b[i]-=prior[i*M+j]*z[j];
    for(let k=0;k<G;k++)h[k]=y[k]+offset(k/4,W);
    for(let t=0;t<rows.length;t++){
      const {poses,edges}=rows[t],u=t/10;
      const dx=offset(u,-1),dy=offset(u,K-1);
      for(let i=0;i<n;i++){
        const x=poses[i][0]+dx,y=poses[i][1]+dy,r=ray[i];
        for(let k=0;k<G;k++)r[k]=Math.sqrt((x-k*.5)**2+(y-h[k])**2);
      }
      for(const [i,j,d] of edges){
        const a=ray[i],c=ray[j];
        let best=Infinity,k=-1,left=a[0]+c[0],mid=a[1]+c[1];
        for(let l=1;l<G-1;l++){
          const right=a[l+1]+c[l+1];
          if(mid<=left&&mid<=right&&mid<best){best=mid;k=l;}
          left=mid;mid=right;
        }
        if(k<0||Math.min(a[k],c[k])<1e-10)continue;
        // Envelope derivative at the interior stationary reflection point.
        const gx=(poses[i][0]+dx-k*.5)/a[k]+(poses[j][0]+dx-k*.5)/c[k];
        const gy=(poses[i][1]+dy-h[k])/a[k]+(poses[j][1]+dy-h[k])/c[k];
        const e=d-best,w=weight/(1+(e/.8)**2);
        let count=0;
        const put=(at,v)=>{index[count]=at;jac[count++]=v;};
        const j0=Math.floor(u),r=u-j0;
        if(j0){put(j0-1,gx*(1-r));put(K+j0-1,gy*(1-r));}
        if(r){put(j0,gx*r);put(K+j0,gy*r);}
        const j1=Math.floor(k/4),v=k/4-j1;
        put(W+j1,-gy*(1-v));
        if(v)put(W+j1+1,-gy*v);
        for(let l=0;l<count;l++){
          const idx=index[l],g=w*jac[l];
          b[idx]+=g*e;
          for(let m=0;m<count;m++)H[idx*M+index[m]]+=g*jac[m];
        }
      }
    }
    const step=solveNormal(H,b);
    for(let i=0;i<M;i++)z[i]+=step[i];
  }
  return Float64Array.from({length:101},(_,i)=>offset(i/2,W));
}
