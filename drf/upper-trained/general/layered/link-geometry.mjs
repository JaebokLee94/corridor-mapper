// Establish a metric startup embedding from observed links. A fully linked
// triangle sets the local gauge, then each new vehicle needs links to three
// already registered vehicles. Different seed triangles handle missing edges.
export function canRegister(edges){
 const n=edges.length,linked=(i,j)=>!!edges[i][j][6];
 let positive=0;for(let i=0;i<n;i++)for(let j=i+1;j<n;j++)if(linked(i,j)&&edges[i][j][5]>.01)positive++;
 if(positive<2)return false; // The noisy observations must still establish a metric extent.
 for(let a=0;a<n;a++)for(let b=a+1;b<n;b++)if(linked(a,b))for(let c=b+1;c<n;c++)if(linked(a,c)&&linked(b,c)){
  const active=new Set([a,b,c]);let changed=true;
  while(active.size<n&&changed){changed=false;
   for(let i=0;i<n;i++)if(!active.has(i)&&[...active].filter(j=>linked(i,j)).length>=3){active.add(i);changed=true;}
  }
  if(active.size===n)return true;
 }
 return false;
}

export function fillMissingLinks(edges,previous,localGauge){
 const n=edges.length;
 if(previous){
  for(let i=0;i<n;i++)for(let j=i+1;j<n;j++)if(!edges[i][j][6]){
   const d=Math.hypot(previous[i][0]-previous[j][0],previous[i][1]-previous[j][1]);edges[i][j][5]=edges[j][i][5]=d;
  }
  return;
 }
 const hasGap=edges.some((row,i)=>row.some((r,j)=>i!==j&&!r[6]));
 if(!hasGap)return;
 // Shortest paths seed the metric completion. Stress updates use only current
 // observed noisy links. Nonpositive finite lengths retain their measured flag
 // and are fitted to the physical distance boundary at zero.
 const metric=edges.map((row,i)=>row.map((r,j)=>i===j?0:r[6]?Math.max(.02,r[5]):Infinity));
 for(let k=0;k<n;k++)for(let i=0;i<n;i++)for(let j=0;j<n;j++)metric[i][j]=Math.min(metric[i][j],metric[i][k]+metric[k][j]);
 let p=localGauge(metric);
 for(let it=0;it<12;it++){
  const next=p.map(a=>a.slice());
  for(let i=0;i<n;i++){let sx=0,sy=0,count=0;
   for(let j=0;j<n;j++)if(i!==j&&edges[i][j][6]){
    const dx=p[i][0]-p[j][0],dy=p[i][1]-p[j][1],l=Math.max(.001,Math.hypot(dx,dy));
    const r=(l-Math.max(0,edges[i][j][5]))/l;sx+=r*dx;sy+=r*dy;count++;
   }
   if(count){next[i][0]-=.65*sx/count;next[i][1]-=.65*sy/count;}
  }
  p=next;
 }
 for(let i=0;i<n;i++)for(let j=i+1;j<n;j++)if(!edges[i][j][6]){
  const d=Math.hypot(p[i][0]-p[j][0],p[i][1]-p[j][1]);edges[i][j][5]=edges[j][i][5]=d;
 }
}
