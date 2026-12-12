// Reuse the prefix-only range features of the original wall estimator.
// Rows contain current/past estimated N x 2 positions and observed ranges
// in metres only. Neither training context nor the source of positions is
// available here. Global consistency is not an absolute position guarantee.
export const D=48;

function motion(rows,n,direct){
  // RMS finite differences in metres / snapshot^k. Log scaling avoids a
  // dominating contribution from a single discontinuity at initialization.
  let speed=0,acc=0,centre=0,jerk=0,pairAcc=0,directMse=0,directMae=0,count=0;
  const T=rows.length,P=n*(n-1)/2;
  const distance=(p,i,j)=>Math.hypot(p[i][0]-p[j][0],p[i][1]-p[j][1]);
  for(let t=0;t<T;t++){
    const p=rows[t].poses,a=rows[t-1]?.poses,b=rows[t-2]?.poses,c=rows[t-3]?.poses;
    if(direct)for(const {i,j,dHat} of rows[t].ranges){
      const e=Math.min(4,Math.abs(distance(p,i-1,j-1)-dHat));
      directMse+=e*e;directMae+=e;count++;
    }
    if(!a)continue;
    for(let k=0;k<2;k++){
      let sum=0;
      for(let i=0;i<n;i++){
        const v=p[i][k]-a[i][k];
        speed+=v*v;
        if(!b)continue;
        const d=v-(a[i][k]-b[i][k]);
        acc+=d*d;sum+=d;
        if(c)jerk+=(d-(a[i][k]-2*b[i][k]+c[i][k]))**2;
      }
      centre+=(sum/n)**2;
    }
    if(b)for(let i=0;i<n;i++)for(let j=i+1;j<n;j++)
      pairAcc+=(distance(p,i,j)-2*distance(a,i,j)+distance(b,i,j))**2;
  }
  const rms=(s,m)=>Math.sqrt(Math.max(0,s)/Math.max(1,m));
  const smooth=(s,m)=>Math.log1p(10*rms(s,m));
  return [rms(speed,(T-1)*n),smooth(acc,(T-2)*n),smooth(centre,T-2),
    smooth(acc-n*centre,(T-2)*n),smooth(jerk,(T-3)*n),smooth(pairAcc,(T-2)*P),
    rms(directMse,count),directMae/Math.max(1,count)];
}

// Weighted averages of the existing local Cauchy inlier scores and clipped
// absolute residuals, then the global RMS and signed inter-map disagreement.
function agreement(columns){
  const sums=[0,0,0,0,0,0],mass=[0,0,0];
  for(const v of columns)if(v[0]){
    for(let k=0;k<2;k++){
      const j=14+9*k,w=v[j];
      sums[k*2]+=w*v[j+1];sums[k*2+1]+=w*v[j+7];mass[k]+=w;
    }
    if(v[2]){sums[4]+=v[3]*v[3];sums[5]+=v[3];mass[2]++;}
  }
  for(let k=0;k<6;k++)sums[k]/=mass[k>>1]||1;
  sums[4]=Math.sqrt(sums[4]);
  return sums;
}

// 101 rows at 1m spacing. Channels 0..31 are the unmodified native features,
// 32..39 motion and range consistency, 40..45 global map statistics, 46 local
// signed difference, 47 actual unclipped physical height (fallback base).
// O(T N² W) work including native features, O(W D + T N²) memory.
export function createFusionFeatures(native){
  return {
    observe(poses,wire){
      return {...native.observe(poses,wire.configs),ranges:wire.slamDirectRanges??[]};
    },
    build(base,physical,rows,n,direct){
      const columns=native.build(base,physical,rows,n,direct),p=native.grid(physical);
      const global=[...motion(rows,n,direct),...agreement(columns)];
      return columns.map((v,x)=>{
        const y=Number.isFinite(p[x])?p[x]:v[1];
        if(!v[0])return [...v,...Array(D-33).fill(0),y];
        let mass=0,total=0;
        for(let k=Math.max(0,x-6);k<=Math.min(x+6,columns.length-1);k++){
          const w=(7-Math.abs(x-k))*columns[k][2];
          mass+=w;total+=w*columns[k][3];
        }
        return [...v,...global,total/(mass||1),y];
      });
    }
  };
}
