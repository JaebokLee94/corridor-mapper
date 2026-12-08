// Vertical grid is recentered on the current wall at each x. Raw response field
// [channels, height offset, x] retains multiple acoustic hypotheses per column.
const Z=49,X=101,B=321;
const clip=(v,a,b)=>Math.max(a,Math.min(b,v));
export function field(view,n,direct,route) {
 const data=new Float32Array(12*Z*X),base=view.baseline.map((v,i)=>Number.isFinite(v)?v:view.cols[i]?.env?.q[4]??NaN);
 const valid=base.map(Number.isFinite);
 for(let x=0;x<X;x++){
   const b=base[x],c=view.cols[x];if(!Number.isFinite(b))continue;
   const planes=[view.tangent,view.plane,view.envelope];
   const factors=[c?.tan,c?.plane,c?.env];let above=0,tail=new Float32Array(B);
   if(c?.env)for(let i=B-1;i>=0;i--){above+=view.envelope[x*B+i];tail[i]=above/(c.env.total+1e-6);}
   for(let z=0;z<Z;z++){
     const dz=(z-24)*.5,k=(z*X+x),set=(ch,v)=>{data[ch*Z*X+k]=v;},y=b+dz,idx=clip(Math.round((y+40)*2),1,B-2),q=x*B+idx;
     for(let j=0;j<3;j++){
       const g=planes[j],h=factors[j];
       set(j,h?Math.log1p(10*(g[q]+.7*(g[q-1]+g[q+1]))/(h.max+1e-5))/2.5:0);
     }
     set(3,Math.log1p(60*tail[idx])/3);set(4,dz/8);set(5,Number.isFinite(view.baseline[x])?1:0);
     set(6,c?clip((y-c.env.q[4])/8,-3,3):0);
     set(7,Number.isFinite(base[x+1]) && Number.isFinite(base[x-1])?clip((base[x+1]-base[x-1])/4,-2,2):0);
     set(8,(n-3)/7);set(9,direct?1:0);set(10,route==='upper'?1:0);set(11,route==='straight'?1:0);
   }
 }
 return {base,valid,data};
}
export function fieldWall(view,n,direct,route) {return field({...view,envelope:view.envelope},n,direct,route);}
