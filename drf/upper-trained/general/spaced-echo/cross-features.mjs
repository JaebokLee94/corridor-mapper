// Signed distances from pairs i-k and j-k to candidate upper-wall tangents.
// If both returns came from one tangent, h_jk-h_ik predicts v_i-v_j. The
// residual can reveal relative lateral motion without inter-vehicle ranges.
// Three normals, O(V³) comparisons per frame; only the last 15 summaries persist.
export class PairHeightDifferences {
 constructor(){this.history=[];}
 step(poses,edges){
  const n=poses.length,summary=poses.map(()=>[]);
  for(const slope of [-.7,0,.7]){
   const norm=Math.hypot(1,slope);
   const u=poses.map(([x,y])=>(x+slope*y)/norm),v=poses.map(([x,y])=>(y-slope*x)/norm);
   const h=poses.map(()=>Array(n).fill(null));
   for(let i=0;i<n;i++)for(let j=i+1;j<n;j++){
    const e=edges[i][j],du=u[i]-u[j];if(e[4]>0&&e[0]>Math.abs(du))h[i][j]=h[j][i]=Math.sqrt(e[0]**2-du**2);
   }
   for(let i=0;i<n;i++){
    const sample=[];
    for(let j=0;j<n;j++)if(i!==j)for(let k=0;k<n;k++)if(h[i][k]!==null&&h[j][k]!==null){
     sample.push((h[j][k]-h[i][k]-(v[i]-v[j]))*norm);
    }
    sample.sort((a,b)=>a-b);
    summary[i].push([...[.15,.5,.85].map(f=>sample.length?sample[Math.round((sample.length-1)*f)]/5:0),Math.log1p(sample.length)/4]);
   }
  }
  this.first??=summary;this.history.push(summary);if(this.history.length>15)this.history.shift();
  return summary.map((row,i)=>row.flatMap((v,j)=>[
   ...v,...v.slice(0,3).map((k,b)=>k-this.first[i][j][b]),
   ...[4,14].map(l=>v[1]-this.history[Math.max(0,this.history.length-1-l)][i][j][1])
  ]).map(z=>Math.max(-8,Math.min(8,z))));
 }
}
