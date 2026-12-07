// Fixed-pose range-only wall update. Each observed path is associated with an
// interior stationary point of the predicted bistatic path length; its height
// derivative is the sum of the two ray directions. Recent measured range changes
// downweight a contact inconsistent with the past motion of the same pair.
// This is applied only to current-prefix wall reports; pose history stays causal.
export class ReflectedWall{
 constructor(){this.history=[];}
 observe(poses,edges){
  const rays=[];for(let i=0;i<poses.length;i++)for(let j=i+1;j<poses.length;j++)rays.push(edges[i][j][0]||0);
  this.history.push({poses:poses.map(q=>q.slice()),rays});
 }
 refine(curves,gain){
  if(!gain||curves.length!==1||curves[0].length<9)return curves;
  const curve=curves[0],xs=curve.map(q=>q[0]),original=curve.map(q=>q[1]),height=original.slice();
  const points=height.length,total=this.history.length,step=Math.max(1,Math.ceil(total/34));
  for(let iteration=0;iteration<2;iteration++){
   const grad=new Float64Array(points),weight=new Float64Array(points);
   for(let t=0;t<total;t+=step){
    const frame=this.history[t],prev=t>=5?this.history[t-5]:null,assign=[];
    const distance=frame.poses.map(([px,py])=>Float64Array.from(height,(v,k)=>Math.hypot(xs[k]-px,v-py)));
    let id=0;for(let i=0;i<frame.poses.length;i++)for(let j=i+1;j<frame.poses.length;j++,id++){
     const r=frame.rays[id];if(!(r>0))continue;
     let lo=0,smallest=Infinity;
     const a=distance[i],b=distance[j];
     for(let k=1;k<points-1;k++){
      const rho=a[k]+b[k];if(rho>smallest||rho>a[k-1]+b[k-1]||rho>a[k+1]+b[k+1])continue;
      lo=k;smallest=rho;
     }
     if(!Number.isFinite(smallest)||Math.abs(r-smallest)>10)continue;
     const x=xs[lo],y=height[lo],der=(y-frame.poses[i][1])/a[lo]+(y-frame.poses[j][1])/b[lo];
     if(der<.35)continue;
     let wt=1/Math.hypot(1,(smallest-r)/2.5);
     if(prev?.rays[id]>0){
      const old=Math.hypot(x-prev.poses[i][0],y-prev.poses[i][1])+Math.hypot(x-prev.poses[j][0],y-prev.poses[j][1]);
      wt/=Math.hypot(1,((smallest-old)-(r-prev.rays[id]))/1.25);
     }
     assign.push([lo,(r-smallest)/der,wt]);
    }
    if(!assign.length)continue;
    const ordered=assign.map(a=>a[1]).sort((a,b)=>a-b);
    const nuisance=(t>3?.4:0)*ordered[(ordered.length-1)>>1];
    for(const [k,err,w] of assign)for(let j=Math.max(0,k-4);j<=Math.min(points-1,k+4);j++){
     const kappa=w*Math.exp(-.5*((xs[j]-xs[k])/2)**2);
     weight[j]+=kappa;grad[j]+=kappa*(err-nuisance);
    }
   }
   for(let j=0;j<points;j++){
    const correction=grad[j]/(weight[j]+2)+.25*(original[j]-height[j]);
    height[j]+=gain*Math.max(-2,Math.min(2,correction));
   }
  }
  return [height.map((v,j)=>[xs[j],v])];
 }
}
