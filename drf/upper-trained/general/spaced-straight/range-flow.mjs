// For a plane with unit normal n the height of its mirror plane is the support
// n·(p_i+p_j)/2 + sqrt(r² - |p_i-p_j|² + (n·(p_i-p_j))²)/2.
// Coherent apparent changes of that height equal −n_x times longitudinal travel.
export class RangeFlow {
 constructor(starts){
  const mx=starts.reduce((s,p)=>s+p[0],0)/starts.length,my=starts.reduce((s,p)=>s+p[1],0)/starts.length;
  this.slopes=[-1.1,-.7,-.4,-.2,0,.2,.4,.7,1.1];
  this.geometry=this.slopes.map(s=>{
   const ny=1/Math.hypot(1,s),nx=s*ny,result=[];
   for(let i=0;i<starts.length;i++)for(let j=i+1;j<starts.length;j++){
    const a=starts[i],b=starts[j],dx=a[0]-b[0],dy=a[1]-b[1];
    result.push({centre:nx*((a[0]+b[0])/2-mx)+ny*((a[1]+b[1])/2-my),along:(ny*dx-nx*dy)**2});
   }return result;
  });
  this.history=[];this.n=starts.length;
 }
 step(ranges,t){
  const h=this.geometry.map(rows=>rows.map(({centre,along},i)=>ranges[i]>0 && ranges[i]**2>along?centre+.5*Math.sqrt(ranges[i]**2-along):NaN));
  const features=[t/99,this.n/10,ranges.filter(r=>r>0).length/ranges.length];
  for(let j=0;j<h.length;j++){
   const v=h[j].filter(Number.isFinite).sort((a,b)=>a-b),mid=v[Math.floor(v.length/2)]??0;
   const dev=v.map(x=>Math.abs(x-mid)).sort((a,b)=>a-b);
   features.push(Math.min(2,(dev[Math.floor(dev.length/2)]??0)/2),Math.max(-3,Math.min(3,mid/12)));
   for(const lag of [2,6,13]){
    const old=this.history.at(-lag)?.[j];let mass=0,diff=0;
    if(old)for(let k=0;k<h[j].length;k++)if(Number.isFinite(old[k])&&Number.isFinite(h[j][k])){
     const w=1/(1+Math.abs(h[j][k]-mid)),delta=Math.max(-2,Math.min(2,(h[j][k]-old[k])/lag));
     diff+=w*delta;mass+=w;
    }
    features.push(diff/Math.max(.01,mass));
   }
  }
  this.history.push(h);if(this.history.length>13)this.history.shift();
  return features;
 }
}
