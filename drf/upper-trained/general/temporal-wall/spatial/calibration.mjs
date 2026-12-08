function filledBase(ys) {
 const found=[];for(let i=0;i<ys.length;i++)if(Number.isFinite(ys[i]))found.push(i);
 if(!found.length)return [];
 let p=0;return ys.map((_,x)=>{while(p+1<found.length&&found[p+1]<=x)p++;const i=found[p],j=found[p+1];if(x<i||j===undefined)return ys[i];return ys[i]+(ys[j]-ys[i])*(x-i)/(j-i);});
}
const clip=(i,n)=>Math.max(0,Math.min(n-1,i));
function conv(w,p,rows,dilation) {
 const m=w[p+'.weight'],b=w[p+'.bias'].data,[out,inp,len]=m.shape;
 return rows.map((_,x)=>Array.from({length:out},(_,j)=>{
   let v=b[j];for(let i=0;i<inp;i++)for(let k=0;k<len;k++)
     v+=m.data[(j*inp+i)*len+k]*rows[clip(x+(k-(len-1)/2)*dilation,rows.length)][i];
   return v;
 }));
}
export function calibrated(obs,weights,warp) {
 const base=filledBase(obs.base);if(!base.length)return obs.base;
 const feat=obs.feat.map((v,x)=>{
   const f=v.slice();let b=0;for(let j=-8;j<=8;j++)b+=base[clip(x+j,base.length)]/17;f[27]=(base[x]-b)/5;return f;
 });
 let h=conv(weights,'first',feat,1).map(row=>row.map(Math.tanh));
 for(let i=0;i<4;i++){
   const d=conv(weights,'layers.'+i,h,2**i);h=h.map((row,x)=>row.map((v,j)=>v+.5*Math.tanh(d[x][j])));
 }
 const z=conv(weights,'last',h,1);return z.map((v,x)=>{
   if(!Number.isFinite(obs.base[x]))return NaN;
   const at=warp?clip(x+7*Math.tanh(v[1]),base.length):x,l=Math.floor(at);
   return base[l]+(base[clip(l+1,base.length)]-base[l])*(at-l)+10*Math.tanh(v[0]);
 });
}
