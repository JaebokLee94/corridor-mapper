// Match current first returns to a stationary map made strictly before this
// packet. The 2x2 update is a robust translation fit. Cells without recent
// measurement coverage and minima at a curve boundary are omitted.
export class ScanMatch{
 constructor(gain=1){this.shift=[0,0];this.points=[];this.cover=new Float64Array(101);this.previous=null;this.gain=gain;this.count=0;}
 setMap(curves){this.points=curves.flatMap(line=>line.map(([x,y],i)=>({x,y,interior:i>0&&i+1<line.length})));}
 step(q,e){
  const g=this.gain;let dx=this.shift[0]*.97,dy=this.shift[1]*.97;
  const active=[];for(let i=0;i<q.length;i++)for(let j=i+1;j<q.length;j++)if(e[i][j][2])active.push([i,j,e[i][j][0]]);
  if(this.previous&&this.points.length&&active.length){
   const terms=[];
   for(const [i,j,r] of active){
    const a=q[i],b=q[j];let best=Infinity,pick;
    for(const p of this.points){const ra=Math.hypot(p.x-a[0]-dx,p.y-a[1]-dy),rb=Math.hypot(p.x-b[0]-dx,p.y-b[1]-dy);
     if(ra+rb<best){best=ra+rb;pick=p;}}
    if(!pick?.interior||this.cover[Math.max(0,Math.min(100,Math.round(pick.x)))]<1||pick.y<Math.max(a[1],b[1])+dy+.3)continue;
    const ra=Math.hypot(a[0]+dx-pick.x,a[1]+dy-pick.y),rb=Math.hypot(b[0]+dx-pick.x,b[1]+dy-pick.y);
    const jx=(a[0]+dx-pick.x)/ra+(b[0]+dx-pick.x)/rb,jy=(a[1]+dy-pick.y)/ra+(b[1]+dy-pick.y)/rb;
    const error=best-r;
    if(Math.abs(error)<5)terms.push([jx,jy,error]);
   }
   if(terms.length>=2){
    // Regularize toward the previously accepted world-frame alignment.
    let aa=2,bb=2,ab=0,u=0,v=0;
    for(const [jx,jy,r] of terms){const w=1/(1+(r/1.15)**2)/Math.sqrt(terms.length);aa+=w*jx*jx;ab+=w*jx*jy;bb+=w*jy*jy;u-=w*jx*r;v-=w*jy*r;}
    const det=aa*bb-ab*ab,clamp=t=>Math.max(-.55,Math.min(.55,t));
    const sx=clamp((bb*u-ab*v)/det),sy=clamp((aa*v-ab*u)/det);
    const gain=terms.reduce((s,[a,b,r])=>s+Math.log1p((r/1.15)**2)-Math.log1p(((r+a*sx+b*sy)/1.15)**2),0)/terms.length;
    if(gain>.008){dx+=g*sx;dy+=g*sy;this.count++;}
   }
  }
  dx=Math.max(-3.5,Math.min(3.5,dx));dy=Math.max(-3.5,Math.min(3.5,dy));
  if(this.previous)for(let i=0;i<q.length;i++)dx=Math.max(dx,this.previous[i][0]+.015-q[i][0]);
  const poses=q.map(([x,y])=>[x+dx,y+dy]);this.previous=poses;this.shift=[dx,dy];
  for(const [i,j] of active){
   const x=.5*(poses[i][0]+poses[j][0]);for(let k=Math.max(0,Math.round(x)-6);k<=Math.min(100,Math.round(x)+6);k++)this.cover[k]+=1-Math.abs(k-x)/7;
  }
  return poses;
 }
}
