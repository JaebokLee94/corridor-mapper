// Local image-source plane fixes vertical displacement over overlapping footprints.
// The median fitted plane offset relative to the fleet is unaffected by a common
// translation, and uses only current observed echoes and the inferred formation.
const slopes=[-1.5,-1,-.65,-.4,-.2,0,.2,.4,.65,1,1.5];
const mid=a=>{a.sort((x,y)=>x-y);return a[(a.length-1)>>1];};
const center=p=>p.reduce((sum,q)=>[sum[0]+q[0]/p.length,sum[1]+q[1]/p.length],[0,0]);
function localPlane(p,edges){
 const fleet=center(p),rr=[];
 for(let i=0;i<p.length;i++)for(let j=i+1;j<p.length;j++)if(edges[i][j][2]){
  const [a,b]=[p[i],p[j]],r=edges[i][j][0];rr.push([a[0]-fleet[0],a[1]-fleet[1],b[0]-fleet[0],b[1]-fleet[1],r]);
 }
 if(rr.length<2)return null;
 const fits=[];
 for(const slope of slopes){
  const c=1/Math.hypot(1,slope),s=slope*c,z=[];
  for(const [x0,y0,x1,y1,r] of rr){
   const length=(x0-x1)*c+(y0-y1)*s,rad=r*r-length*length;if(rad<=0)continue;
   const va=-x0*s+y0*c,vb=-x1*s+y1*c,h=.5*(va+vb+Math.sqrt(rad));if(h>Math.max(va,vb))z.push(h);
  }
  if(z.length<2)continue;const h=mid(z),scale=.45+1.48*mid(z.map(v=>Math.abs(v-h)));
  const err=z.reduce((sum,v)=>sum+Math.min((v-h)**2,9),0)/z.length;
  fits.push({slope,h:h/c,err:err+.08*slope*slope,scale});
 }
 if(!fits.length)return null;
 const best=Math.min(...fits.map(q=>q.err)),scale=Math.min(2.25,Math.max(.2,3/rr.length));
 const ws=fits.map(q=>Math.exp(-.5*(q.err-best)/scale)),mass=ws.reduce((a,b)=>a+b);
 return {center:fleet,slope:fits.reduce((s,q,j)=>s+ws[j]*q.slope,0)/mass,
         h:fits.reduce((s,q,j)=>s+ws[j]*q.h,0)/mass};
}
export class EchoMotion{
 constructor(gain){this.gain=gain;this.history=[];}
 correction(raw,edges){
  if(!this.gain)return 0;
  const cur=localPlane(raw,edges);this.current=cur;if(!cur)return 0;
  const options=[];for(const lag of [1,4,9]){
    const old=this.history.at(-lag);if(!old)continue;
    const dx=cur.center[0]-old.center[0],slope=(cur.slope+old.slope)/2;
    if(Math.abs(dx)>15)continue;
    options.push(old.center[1]+slope*dx+old.h-cur.h-cur.center[1]);
  }
  return options.length?this.gain*Math.max(-3,Math.min(3,mid(options))):0;
 }
 commit(positions){
  if(!this.gain)return;
  this.history.push(this.current?{...this.current,center:center(positions)}:null);
  if(this.history.length>9)this.history.shift();
 }
}
