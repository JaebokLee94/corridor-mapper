import {linear,mean,swish} from './causal-refinement.mjs';
import {fillCurves} from './fuse-curves.mjs';

const step=.75,levels=129,xGrid=Array.from({length:25},(_,i)=>-18+1.5*i);
const clamp=(v,lo,hi)=>Math.max(lo,Math.min(hi,v));
function softmax(logits){
 const z=Math.max(...logits),v=logits.map(x=>Math.exp(x-z)),s=v.reduce((a,b)=>a+b,0);return v.map(x=>x/s);
}
// A snapshot estimates two possible y profiles at 25 query x coordinates.
// Pooling over the supplied vehicle pairs accepts any supported fleet size.
export function snapshotProfile(w,poses,configs){
 const center=mean(poses),edges=[];
 for(const {i,j,paths} of configs){
  let a=poses[i-1].map((v,k)=>v-center[k]),b=poses[j-1].map((v,k)=>v-center[k]);
  if(a[0]>b[0]||(a[0]===b[0]&&a[1]>b[1]))[a,b]=[b,a];
  const ds=paths.map(p=>p.dHat).filter(d=>d>0&&Number.isFinite(d)).sort((u,v)=>u-v),d=ds[0]??0;
  const vx=a[0]-b[0],vy=a[1]-b[1],base=Math.hypot(vx,vy);
  const x=[1,a[0]/18,a[1]/9,b[0]/18,b[1]/9,base/25,d/36,(ds[1]??d)/36,(ds[2]??ds[1]??d)/36,Math.min(6,ds.length)/4,
   Math.sqrt(Math.max(0,d*d-base*base))/36,(a[1]+b[1])/15];
  const z=linear(w,'enc.2',linear(w,'enc.0',x,swish),swish);
  edges.push({z,vx,vy,mid:[(a[0]+b[0])/2,(a[1]+b[1])/2],d,cxx:Math.max(.001,(d*d-vy*vy)/4),det:d*d*(d*d-base*base)/16});
 }
 if(!edges.length)return null;
 const global=mean(edges.map(e=>e.z));
 const prob=xGrid.map(x=>{
  const avg=Array(32).fill(0),max=Array(32).fill(-Infinity);
  for(const {z,vx,vy,mid,cxx,det} of edges){
   const u=x-mid[0],inside=1-u*u/cxx,h=Math.sqrt(Math.max(0,inside)*Math.max(0,det/cxx)),y=mid[1]+vx*vy*u/(4*cxx);
   const rel=[u/18,clamp(y+h,-72,72)/24,clamp(y-h,-72,72)/24,clamp(inside,-2,1),Number(inside>0&&det>0)];
   const f=linear(w,'query.2',linear(w,'query.0',[...z,...rel],swish),swish);
   for(let k=0;k<32;k++){avg[k]+=f[k]/edges.length;max[k]=Math.max(max[k],f[k]);}
  }
  const hidden=linear(w,'head.2',linear(w,'head.0',[...avg,...max,...global,x/18],swish),swish),out=linear(w,'head.4',hidden);
  return [softmax(out.slice(0,130)),softmax(out.slice(130))];
 });
 return {center,prob};
}
function ridge(rows,left,bottom,origin,threshold,smooth){
 const W=rows[0].length-1,back=[];let prev=new Float64Array(W);
 for(const row of rows){
  const next=prev.slice(),index=Int32Array.from({length:W},(_,i)=>i);
  for(let j=1;j<W;j++)if(next[j-1]+smooth<next[j]){next[j]=next[j-1]+smooth;index[j]=index[j-1];}
  for(let j=W-2;j>=0;j--)if(next[j+1]+smooth<next[j]){next[j]=next[j+1]+smooth;index[j]=index[j+1];}
  let lo=0;for(let j=1;j<W;j++)if(prev[j]<prev[lo])lo=j;
  let min=Infinity;
  for(let j=0;j<W;j++){
   if(next[j]>prev[lo]+5){next[j]=prev[lo]+5;index[j]=lo;}
   next[j]-=Math.log(Math.max(1e-10,row[j]));min=Math.min(min,next[j]);
  }
  for(let j=0;j<W;j++)next[j]-=min;back.push(index);prev=next;
 }
 let idx=0;for(let k=1;k<W;k++)if(prev[k]<prev[idx])idx=k;
 const states=Array(rows.length);for(let t=rows.length-1;t>=0;t--){states[t]=idx;idx=back[t][idx];}
 const curves=[];let line=[];
 for(const [t,row] of rows.entries()){
  const k=states[t];let total=0,v=0;
  for(let j=Math.max(k-1,0);j<=Math.min(k+1,W-1);j++){total+=row[j];v+=row[j]*j;}
  const point=[origin[0]+step*(t+left),origin[1]+step*(bottom+v/Math.max(1e-12,total))];
  const keep=1-row[W]>=threshold&&total>.025;
  if(!keep||(line.length&&Math.abs(point[1]-line.at(-1)[1])>4)){if(line.length>1)curves.push(line);line=[];}
  if(keep)line.push(point);
 }
 if(line.length>1)curves.push(line);return curves;
}
export class ProfileMap{
 constructor(w,anchor,stride=3,contextProfile){
  this.w=w;this.anchor=anchor.slice();this.stride=stride;this.contextProfile=contextProfile;
  this.bins=new Map();this.minY=Infinity;this.maxY=-Infinity;
  this.contextSamples=0;this.totalSamples=0;
 }
 observe(t,poses,configs,context){
  if((t-1)%this.stride||!configs.some(c=>c.paths.some(p=>p.dHat>0)))return;
  const useContext=this.contextProfile && context?.weight<.5 && context.hidden?.length===poses.length;
  const record=useContext?this.contextProfile(poses,context.hidden):snapshotProfile(this.w,poses,configs);
  if(record){
   this.add(record);
   if(useContext)this.contextSamples++;
   this.totalSamples++;
  }
 }
 add(record){
  const {center,prob}=record,dx=center[0]-this.anchor[0],qy=(center[1]-this.anchor[1]-48)/step,h=Math.floor(qy),part=qy-h;
  this.minY=Math.min(this.minY,h);this.maxY=Math.max(this.maxY,h+levels);
  for(let k=Math.ceil((dx-18)/step);k<=(dx+18)/step;k++){
   const u=k*step-dx,q=(u+18)/1.5,j=Math.floor(q);if(j<0||j>=24)continue;
   const w=Math.max(.12,1-Math.abs(u)/22),d=q-j;
   let cell=this.bins.get(k);
   if(!cell){cell={weight:0,absent:[0,0],mass:[new Map(),new Map()]};this.bins.set(k,cell);}
   cell.weight+=w;
   for(let s=0;s<2;s++){
    const a=prob[j][s],b=prob[j+1][s],map=cell.mass[s];
    cell.absent[s]+=w*((1-d)*a[levels]+d*b[levels]);
    for(let l=0;l<levels;l++){
     const value=w*((1-d)*a[l]+d*b[l]);map.set(h+l,(map.get(h+l)??0)+(1-part)*value);map.set(h+l+1,(map.get(h+l+1)??0)+part*value);
    }
   }
  }
 }
 profiles(threshold=.6,smooth=.6){
  if(!this.bins.size)return [];
  const keys=[...this.bins.keys()],lo=Math.min(...keys),hi=Math.max(...keys),bottom=this.minY,width=this.maxY-bottom+1,out=[];
  for(let s=0;s<2;s++){
   const rows=[];
   for(let k=lo;k<=hi;k++){
    const cell=this.bins.get(k),row=new Float64Array(width+1);
    if(cell){for(const [z,v] of cell.mass[s])row[z-bottom]=v/cell.weight;row[width]=cell.absent[s]/cell.weight;}else row[width]=1;
    rows.push(row);
   }
   out.push(...ridge(rows,lo,bottom,this.anchor,threshold,smooth));
  }
  return out;
 }
 curves(base){
  if(!this.bins.size)return base;
  const contextual=this.contextSamples>this.totalSamples/2;
  return fillCurves(base,this.profiles(contextual ? .35 : .6,contextual ? .3 : .6),null);
 }
}
