// A horizontal reflector gives r_ij(t) ≈ 2h(x_mid) − y_i − y_j. Curvature
// makes the reflected range profiles of links sharing a vehicle similar after
// a horizontal shift. Estimate that shift from received echoes and odometry,
// then accept a proposed formation only if its complete measured range fit improves.
export function estimateStartX(frames,vehicles,sign){
  const profiles=new Map();
  for(const {moves,links} of frames)for(const {i,j,paths} of links){
    if(!paths.length)continue;
    const key=i*vehicles+j;
    if(!profiles.has(key))profiles.set(key,[]);
    const a=moves[i],b=moves[j],value=Math.min(...paths.map(p=>p.dHat))+sign*(a[1]+b[1]);
    profiles.get(key).push([(a[0]+b[0])*.5,value]);
  }
  for(const rows of profiles.values())rows.sort((a,b)=>a[0]-b[0]);
  const profile=(a,b)=>profiles.get(Math.min(a,b)*vehicles+Math.max(a,b));
  const xs=[0];
  for(let i=1;i<vehicles;i++){
    const estimates=[];
    for(let c=1;c<vehicles;c++)if(c!==i){
      const first=profile(c,i),second=profile(c,0);
      if(!first||!second||Math.min(first.length,second.length)<10)continue;
      const overlap=Math.min(first.at(-1)[0],second.at(-1)[0])-Math.max(first[0][0],second[0][0]);
      const limit=Math.floor(Math.min(10,overlap/4));
      if(limit<2)continue;
      let best=Infinity,shift=0;
      for(let d=-limit;d<=limit;d+=.5){
        const residuals=[];
        for(let a=0,b=0;a<first.length;a++){
          const [x,y]=first[a],q=x+d;
          // All offsets compare the same interior region.
          if(x<second[0][0]+limit||x>second.at(-1)[0]-limit)continue;
          while(b+1<second.length&&second[b+1][0]<q)b++;
          if(b+1===second.length)break;
          const lo=second[b],hi=second[b+1],dx=hi[0]-lo[0];
          if(!(dx>0&&dx<=4))continue;
          residuals.push(y-lo[1]-(q-lo[0])*(hi[1]-lo[1])/dx);
        }
        if(residuals.length<6)continue;
        residuals.sort((a,b)=>a-b);
        const center=residuals[residuals.length>>1];
        const deviations=residuals.map(v=>Math.abs(v-center)).sort((a,b)=>a-b);
        const retained=Math.ceil(.8*deviations.length);
        const loss=deviations.slice(0,retained).reduce((s,v)=>s+v,0)/retained;
        if(loss<best || loss===best&&Math.abs(d)<Math.abs(shift)){best=loss;shift=d;}
      }
      if(Number.isFinite(best))estimates.push(2*shift);
    }
    if(!estimates.length)return null;
    estimates.sort((a,b)=>a-b);
    xs.push((estimates[(estimates.length-1)>>1]+estimates[estimates.length>>1])*.5);
  }
  return xs;
}
