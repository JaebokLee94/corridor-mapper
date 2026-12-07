// Each echo-supported probe predicts five nearby ordinates in absolute metres.
// The map retains sufficient statistics per 1 m bin and uses no future packets.
const affine=(x,l)=>l.w.map((w,j)=>w.reduce((s,v,i)=>s+v*x[i],l.b[j]));
const relu=row=>row.map(z=>Math.max(0,z));
const average=rows=>rows[0].map((_,j)=>rows.reduce((s,r)=>s+r[j],0)/rows.length);
const clamp=v=>Math.max(-8,Math.min(8,v));
export class RayReadout{
 constructor(weights,n){this.w=weights;this.h=Array.from({length:n},()=>Array(weights.enc.b.length).fill(0));this.sum=new Float64Array(101);this.count=new Float64Array(101);}
 observe(poses,features){
  const w=this.w,f=features.map((r,i)=>{const v=r.slice(0,82),p=poses[i],ax=v[76]*6,ay=v[77]*25,t=99*v[80];v[77]=0;
   return [...v,...[(p[0]-ax-.94*t)/8,(p[1]-ay)/16,(p[0]-poses[0][0])/12,(p[1]-poses[0][1])/20].map(clamp)];});
  const encoded=f.map(a=>relu(affine(a,w.enc))),pool=average(encoded),g=w.gru,H=pool.length;
  this.h=this.h.map((old,i)=>{
   const x=affine([...encoded[i],...pool],{w:g.weight_ih_l0,b:g.bias_ih_l0}),z=affine(old,{w:g.weight_hh_l0,b:g.bias_hh_l0});
   return old.map((v,j)=>{const r=1/(1+Math.exp(-x[j]-z[j])),u=1/(1+Math.exp(-x[H+j]-z[H+j]));return v*u+(1-u)*Math.tanh(x[2*H+j]+r*z[2*H+j]);});
  });
  const hp=average(this.h);
  for(let i=0;i<poses.length;i++){
   if(features[i][15]<=0)continue;
   const [px,py]=poses[i],out=affine(relu(affine([...encoded[i],...this.h[i],...hp],w.hidden)),w.out).map(z=>py+20*features[i][3]+8*z);
   for(let x=Math.max(0,Math.ceil(px-6));x<=Math.min(100,Math.floor(px+6));x++){
    const d=x-px,idx=(d+6)/3,k=Math.min(3,Math.max(0,Math.floor(idx))),a=idx-k,wt=Math.exp(-.5*(d/3.8)**2);
    this.sum[x]+=wt*((1-a)*out[k]+a*out[k+1]);this.count[x]+=wt;
   }
  }
 }
 curves(){
  const lines=[];let line=[];
  for(let x=0;x<=100;x++){if(this.count[x]>.1)line.push([x,this.sum[x]/this.count[x]]);else{if(line.length>1)lines.push(line);line=[];}}
  if(line.length>1)lines.push(line);return lines;
 }
}
// Blend the measured-ellipse support with a learned local ordinate when both
// exist. Learned coverage beyond measured support is left to the caller.
export function fuseWall(physical,ray,weight){
 if(weight===1)return ray;
 const grid=new Map(ray.flat().map(([x,y])=>[x,y]));
 return physical.map(line=>line.map(([x,y])=>{const left=Math.floor(x),a=x-left,y0=grid.get(left),y1=grid.get(left+1)??y0;
  if(y0==null)return [x,y];return [x,(1-weight)*y+weight*((1-a)*y0+a*y1)];}));
}
