// Each x-column pools only the observed prefix. Bistatic range stationary
// points approximate physical contacts. Treat the pooled pair statistics as
// features, not a count of independent measurements.
// For R observed pairs, W=101, O(RW) time and O(R+W) stored values.
const W=101,clamp=(x,a,b)=>Math.min(b,Math.max(a,x));
export function grid(lines){
 const y=new Float64Array(W).fill(NaN);
 for(const line of lines)for(let j=1;j<line.length;j++){
   const [a,h]=line[j-1],[b,k]=line[j];
   if(b>a)for(let x=Math.max(0,Math.ceil(a));x<=Math.min(W-1,b);x++)y[x]=h+(k-h)*(x-a)/(b-a);
 }
 return y;
}
function accumulate(h,rows,n){
 const vote=Array.from({length:W},()=>new Float64Array(9));
 const r=new Float64Array(W),p=Array.from({length:n},()=>new Float64Array(W));
 for(const {poses,edges} of rows){
   for(let i=0;i<n;i++)for(let x=0;x<W;x++){
    const [a,b]=poses[i];
    p[i][x]=Math.sqrt((a-x)**2+(b-h[x])**2);
   }
   for(const [i,j,z,count] of edges){
    let min=Infinity,k=-1;
    for(let x=0;x<W;x++)r[x]=p[i][x]+p[j][x];
    for(let x=1;x<W-1;x++)if(r[x]<=r[x-1]&&r[x]<=r[x+1]&&r[x]<min){min=r[x];k=x;}
    if(k<0)continue;
    const e=min-z,w=1/(1+e*e),s=vote[k],a=poses[i],b=poses[j];
    const u=(k-a[0])/p[i][k],v=(k-b[0])/p[j][k];
    const t=(h[k]-a[1])/p[i][k]+(h[k]-b[1])/p[j][k];
    s[0]++;s[1]+=w;s[2]+=w*e;s[3]+=w*(u+v)*e;s[4]+=(u+v)**2;
    s[5]+=w*t*e;s[6]+=Math.min(5,count);s[7]+=Math.min(4,Math.abs(e));s[8]+=u+v;
   }
 }
 return vote.map((_,x)=>{
   const s=new Float64Array(9);
   for(let a=Math.max(0,x-4);a<=Math.min(W-1,x+4);a++){
    const w=1-Math.abs(x-a)/5;
    for(let k=0;k<9;k++)s[k]+=w*vote[a][k];
   }
   const d=Math.max(.1,s[0]);
   return [Math.log1p(s[0]*6/(n*(n-1))),s[1]/d,s[2]/d,s[3]/d,s[4]/d,s[5]/d,s[6]/d,s[7]/d,s[8]/d];
 });
}
export function observe(poses,configs){
 const edges=[];
 for(const {i,j,paths} of configs){
  let z=Infinity;
  for(const {dHat} of paths)if(dHat>0&&dHat<z)z=dHat;
  if(z<Infinity)edges.push([i-1,j-1,z,paths.length]);
 }
 return {poses,edges};
}
export function build(base,phys,rows,n,direct){
 const b=grid(base),p=grid(phys),a=accumulate(b,rows,n),d=accumulate(p,rows,n);
 return Array.from(b,(y,x)=>{
   if(!Number.isFinite(y))return Array(32).fill(0);
   const at=(v,j)=>Number.isFinite(v[j])?v[j]:y;
   return [1,y,Number.isFinite(p[x])?1:0,clamp(at(p,x)-y,-8,8),
     at(b,x+1)-at(b,x-1),at(b,x+1)+at(b,x-1)-2*y,
     at(p,x+1)-at(p,x-1),at(p,x+1)+at(p,x-1)-2*at(p,x),
     at(b,x+4)-at(b,x-4),at(b,x+4)+at(b,x-4)-2*y,
     at(p,x+4)-at(p,x-4),at(p,x+4)+at(p,x-4)-2*at(p,x),
     n===10?1:0,direct?1:0,...a[x],...d[x]];
 });
}
