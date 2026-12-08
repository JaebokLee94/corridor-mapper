import {ridge} from './geometry.mjs';
export function readFeatures(view,n,direct) {
  const tangent=ridge(view,'tangent'), plane=ridge(view,'plane'), fusion=ridge(view,'fusion');
  const base=view.baseline.map((v,x)=>Number.isFinite(v)?v:Number.isFinite(fusion[x])?fusion[x]:NaN);
  const sorted=view.cols.map((c,x)=>{
    const b=base[x];if(!Number.isFinite(b))return null;
    const val=(a,div=6)=>Number.isFinite(a)?Math.max(-5,Math.min(5,(a-b)/div)):0;
    const grad=(arr,delta)=>{const u=arr[Math.max(0,x-delta)],v=arr[Math.min(100,x+delta)];return Number.isFinite(u)&&Number.isFinite(v)?Math.max(-3,Math.min(3,(v-u)/(2*delta))):0;};
    return [Number.isFinite(view.baseline[x])?1:0,c?1:0,c?.tan?1:0,c?.plane?1:0,(n-3)/7,direct?1:0,
      val(tangent[x]),val(plane[x]),val(fusion[x]),...Array.from({length:6},(_,i)=>val(c?.env?.q[i])),
      val(c?.tan?.peak),val(c?.plane?.peak),val(c?.tan?.q[1]),val(c?.plane?.q[1]),
      ...[c?.tan,c?.plane,c?.env].map(g=>Math.log1p(g?.total??0)/5),
      grad(base,1),grad(base,4),grad(tangent,2),grad(plane,2),grad(fusion,3),Math.max(-4,Math.min(4,b/25))];
  });
  return {tangent,plane,fusion,base,feat:sorted.map(v=>v??Array(28).fill(0))};
}
