// Orient the metric startup shape in the world with the single surveyed anchor.
// Reflection-height differences weakly favor a vertical orientation on a single
// active wall. With two active walls the ambiguous optical term is omitted.
export function startupHypotheses(edges,gauge,anchor,kind){
 const n=edges.length,z=edges.map(row=>row.map(e=>e[4]>.0?.5*Math.sqrt(Math.max(0,e[0]**2-e[5]**2)):0));
 const h=z.map(row=>{let total=0,count=0;for(let j=0;j<n;j++)for(let k=0;k<n;k++)if(row[j]>0&&row[k]>0&&z[j][k]>0){total+=Math.min(50,row[j]*row[k]/Math.max(.05,z[j][k]));count++;}
  return count?total/count:row.reduce((s,v)=>s+v,0)/Math.max(1,row.filter(v=>v>0).length);});
 const dy=h.map(v=>(h[0]-v)*(kind==='lower'?-1:1)),use=z.map(row=>h[0]>0&&row.some(v=>v>0));
 const scores=[],points=[];
 for(const mirror of [1,-1])for(let j=0;j<36;j++){
  const co=Math.cos(2*Math.PI*j/36),si=Math.sin(2*Math.PI*j/36);
  const q=gauge.map(([x,y])=>[co*x-si*mirror*y,si*x+co*mirror*y]);
  const cx=q.reduce((s,a)=>s+a[0],0)/n,cy=q.reduce((s,a)=>s+a[1],0)/n;
  const variance=q.reduce((s,a)=>s+(a[1]-cy)**2,0)/n;
  const opt=q.reduce((s,a,i)=>s+(use[i]?Math.min(9,((a[1]-dy[i])/2.6)**2):0),0)/Math.max(1,use.filter(Boolean).length);
  scores.push(-.5*((anchor[0]+cx-3.5)/(n===10?1.15:1.8))**2-.5*variance/16-(kind==='both'?0:.8*opt));points.push(q);
 }
 const max=Math.max(...scores),w=scores.map(s=>Math.exp(s-max)),mass=w.reduce((a,b)=>a+b,0);
 return gauge.map((_,i)=>{
  const m=[0,1].map(k=>points.reduce((s,q,j)=>s+w[j]*q[i][k]/mass,0));
  return [...m,...[0,1].map(k=>Math.sqrt(points.reduce((s,q,j)=>s+w[j]*(q[i][k]-m[k])**2/mass,0))),dy[i]];
 });
}

export function fieldFlow(local,e,kind,history){
 const n=e.length,pairs=[],sign=kind==='lower'?-1:1,results=e.map(row=>Array(row.length));
 for(let i=0;i<n;i++)for(let j=i+1;j<n;j++){
  const [x,y]=local[i],[xx,yy]=local[j],r=e[i][j][0];
  pairs.push({i,j,x:(x+xx)/2,h:sign*(y+yy)/2+.5*Math.sqrt(Math.max(0,r*r-(x-xx)**2)),valid:e[i][j][4]>0});
 }
 history.push(pairs);if(history.length>16)history.shift();
 for(const p of pairs){
  const f=[];
  for(const lag of [3,8,15]){
   const old=history[Math.max(0,history.length-1-lag)];
   for(const speed of [.55,.95,1.45]){
    let mass=0,total=0;for(const q of old)if(q.valid){const w=Math.exp(-.5*((p.x-q.x+speed*lag)/3)**2);mass+=w;total+=w*q.h;}
    const agree=mass>.25&&p.valid;f.push(agree?Math.max(-4,Math.min(4,(p.h-total/mass)/4)):0,+agree);
   }
  }
  let m=0,mx=0,my=0,x2=0,xy=0,y2=0;
  for(const q of pairs)if(q.valid){const dx=q.x-p.x,w=Math.exp(-.5*(dx/4)**2);m+=w;mx+=w*dx;my+=w*q.h;x2+=w*dx*dx;xy+=w*dx*q.h;y2+=w*q.h*q.h;}
  m=Math.max(.01,m);f.push(Math.max(-3,Math.min(3,(xy-mx*my/m)/(Math.max(0,x2-mx*mx/m)+1))),Math.sqrt(Math.max(0,y2/m-(my/m)**2))/5,p.valid?(p.h-my/m)/4:0);
  results[p.i][p.j]=results[p.j][p.i]=f;
 }
 return results;
}
