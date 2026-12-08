// For measured path length r and focal separation d, the ellipse shape matrix
// is ((r²-||d||²)I + d dᵀ)/4. One column stores observed upper-arc heights.
// State O(X*H), work O(number of measured pairs * X), X=101, H=96.
const X=101,H=96,low=-32;
const clamp=(x,a,b)=>Math.min(b,Math.max(a,x));
export function raster(curves){
 const out=new Float64Array(X).fill(NaN), counts=new Uint16Array(X);
 for(const path of curves??[])for(let i=1;i<path.length;i++){
  let [a,b]=[path[i-1],path[i]];if(b[0]<a[0])[a,b]=[b,a];
  for(let k=Math.max(0,Math.ceil(a[0]));k<=Math.min(X-1,Math.floor(b[0]));k++){
   const height=a[1]+(b[1]-a[1])*(k-a[0])/Math.max(.000001,b[0]-a[0]);
   out[k]=Number.isFinite(out[k])?(out[k]*counts[k]+height)/(counts[k]+1):height;counts[k]++;
  }
 }
 return out;
}
export class EllipseProfile {
 constructor(n){
  this.n=n;this.count=new Float64Array(X);this.near=new Float64Array(X);this.max=new Float64Array(X).fill(-Infinity);
  this.hist=new Float64Array(X*H);this.nearMax=new Float64Array(X).fill(-Infinity);this.minX=Infinity;this.maxX=-Infinity;
 }
 observe(wire,poses){
  if(poses.some(p=>!p))return;
  for(const {i,j,paths} of wire.configs){
   if(!paths.length)continue;
   const p=poses[i-1],q=poses[j-1],cx=(p[0]+q[0])*.5,cy=(p[1]+q[1])*.5,dx=p[0]-q[0],dy=p[1]-q[1];
   const r=Math.min(...paths.map(v=>v.dHat)),b2=(r*r-dx*dx-dy*dy)/4;
   if(b2<.25)continue;
   const xx=b2+dx*dx/4,xy=dx*dy/4,yy=b2+dy*dy/4,radius=Math.sqrt(xx),height=Math.sqrt(Math.max(0,yy-xy*xy/xx));
   this.minX=Math.min(this.minX,cx);this.maxX=Math.max(this.maxX,cx);
   for(let k=Math.max(0,Math.ceil(cx-radius));k<=Math.min(X-1,Math.floor(cx+radius));k++){
    const d=k-cx,w=d/radius,v=cy+xy/xx*d+height*Math.sqrt(Math.max(0,1-w*w)),bin=clamp(Math.floor(v-low),0,H-1);
    this.hist[k*H+bin]++;this.max[k]=Math.max(this.max[k],v);this.count[k]++;
    if(Math.abs(w)<.45){this.near[k]++;this.nearMax[k]=Math.max(this.nearMax[k],v);}
   }
  }
 }
 features(curves){
  const raw=raster(curves),rows=[],values=[];
  for(let k=0;k<X;k++){
   const has=this.count[k]>0,top=has?this.max[k]:0,nt=this.near[k]?this.nearMax[k]:top;
   const q=[.98,.90,.70,.45].map(f=>{
    if(!has)return top;let acc=0;
    for(let b=H-1;b>=0;b--){acc+=this.hist[k*H+b];if(acc>=(1-f)*this.count[k])return low+b+.5;}
    return low+.5;
   });
   const base=Number.isFinite(raw[k])?raw[k]:top, valid=has && k>=this.minX-6 && k<=this.maxX+6;
   values.push({top,nt,base,valid,q,hasNative:Number.isFinite(raw[k]),count:this.count[k]});
  }
  for(let k=0;k<X;k++){
   const v=values[k];
   const features=[this.n/10,k/100,v.top/25,(v.base-v.top)/8,(v.nt-v.top)/8,+v.hasNative,...v.q.map(x=>(x-v.top)/8),
    Math.log1p(v.count)/9,Math.log1p(this.near[k])/9,Math.min(1,Math.abs(k-this.minX)/12),Math.min(1,Math.abs(this.maxX-k)/12)];
   for(const off of [-8,-4,-2,2,4,8]){
    const z=values[clamp(k+off,0,X-1)];features.push((z.top-v.top)/6,(z.q[0]-v.q[0])/6,(z.base-v.base)/6,+z.hasNative);
   }
   rows.push({f:features.map(x=>Number.isFinite(x)?clamp(x,-7,7):0),...v});
  }
  return rows;
 }
}
