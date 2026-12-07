// Upper branch of each measured bistatic ellipse. For a noisy shortest echo the
// largest supported upper ordinates approximate the envelope tangent to the wall.
// Inputs: time-ordered estimated foci and reflected lengths in m; output: (x,y) runs.
// Per snapshot O(101 V² log V), O(101 T) stored upper-quantile summaries.
const width=101,missing=-1e4;
function layer(rows,params,dilation){
 const radius=(params.w[0][0].length-1)/2;
 return rows.map((_,x)=>params.w.map((out,j)=>{
  let v=params.b[j];
  for(let i=0;i<out.length;i++)for(let k=0;k<out[i].length;k++){
   const u=Math.min(width-1,Math.max(0,x+(k-radius)*dilation));
   v+=out[i][k]*rows[u][i];
  }
  return v;
 }));
}
function fill(values,available){
 let first=available.indexOf(true),last=first;
 for(let j=0;j<=first;j++)values[j]=values[first];
 for(let j=first+1;j<width;j++)if(available[j]){
  for(let i=last+1;i<j;i++)values[i]=values[last]+(values[j]-values[last])*(i-last)/(j-last);
  last=j;
 }
 for(let j=last+1;j<width;j++)values[j]=values[last];
 return values;
}
export class UpperEnvelope{
 constructor(weights){this.w=weights;this.hi=[];this.q75=[];}
 observe(poses,edges){
  const cols=Array.from({length:width},()=>[]);
  for(let i=0;i<poses.length;i++)for(let j=i+1;j<poses.length;j++){
   const [r,,,,count]=edges[i][j],a=poses[i],b=poses[j];
   const dx=b[0]-a[0],dy=b[1]-a[1],bb=(r*r-dx*dx-dy*dy)*.25;if(!(count>0&&bb>0))continue;
   const xx=bb+.25*dx*dx,cx=(a[0]+b[0])*.5,cy=(a[1]+b[1])*.5;
   const radius=Math.sqrt(xx),slope=.25*dx*dy/xx,height=r*Math.sqrt(bb/xx)*.5;
   for(let x=Math.max(0,Math.ceil(cx-radius));x<=Math.min(width-1,Math.floor(cx+radius));x++){
    const d=x-cx;cols[x].push(cy+slope*d+height*Math.sqrt(Math.max(0,1-d*d/xx)));
   }
  }
  const hi=[],q75=[];
  for(const v of cols){
   v.sort((a,b)=>b-a);hi.push(v[0]??missing);q75.push(v[Math.floor(.25*(v.length-1))]??missing);
  }
  this.hi.push(hi);this.q75.push(q75);
 }
 features(){
  const hi=[],lo=[];
  for(let x=0;x<width;x++){
   const select=frames=>frames.map(f=>f[x]).filter(v=>v>missing).sort((a,b)=>b-a);
   hi.push(select(this.hi));lo.push(select(this.q75));
  }
  const available=hi.map(r=>r.length>0);if(!available.includes(true))return null;
  const q=(table,p)=>fill(table.map(v=>v[Math.floor((v.length-1)*(1-p))]),available);
  const base=q(hi,.95),a=[1,.85,.7,.5].map(p=>q(hi,p)),b=[.98,.9,.7].map(p=>q(lo,p));
  const feat=base.map((v,x)=>[
   ...[...a,...b].map(row=>(row[x]-v)/5),Math.log1p(hi[x].length)/4,
   (v-base[Math.max(0,x-1)])/2,(base[Math.min(width-1,x+1)]-v)/2
  ].map(k=>Math.min(8,Math.max(-8,k))));
  return {feat,base,available};
 }
 predict(feat){
  let h=layer(feat,this.w.enc,1).map(row=>row.map(v=>Math.max(0,v)));
  for(let i=0;i<3;i++){
   const d=layer(h,this.w.layers[i],2**i);h=h.map((row,x)=>row.map((v,j)=>v+.35*Math.max(0,d[x][j])));
  }
  return layer(h,this.w.out,1).map(v=>v[0]);
 }
 correct(curves){
  if(!curves.length)return curves;
  const data=this.features();if(!data)return curves;
  const pts=curves.flat().slice().sort((a,b)=>a[0]-b[0]);if(!pts.length)return curves;
  const support=[],distance=[],ym=[];let idx=0;
  for(let x=0;x<width;x++){
   while(idx+1<pts.length&&pts[idx+1][0]<=x)idx++;
   const l=pts[idx],r=pts[Math.min(idx+1,pts.length-1)];
   const mix=l===r?0:Math.max(0,Math.min(1,(x-l[0])/Math.max(1e-10,r[0]-l[0])));
   ym.push(l[1]+mix*(r[1]-l[1]));
   support.push(+(curves.some(line=>line[0][0]<=x&&x<=line.at(-1)[0])));
   distance.push(Math.min(15,Math.abs(x-l[0]),Math.abs(x-r[0])));
  }
  const {feat,base,available}=data;
  const input=feat.map((row,x)=>{
   const prev=ym[Math.max(0,x-1)],next=ym[Math.min(width-1,x+1)];
   return [...row,(base[x]-ym[x])/5,support[x],distance[x]/4,(next-prev)/2,prev+next-2*ym[x],+available[x]].map(v=>Math.min(8,Math.max(-8,v)));
  });
  const correction=this.predict(input).map(z=>4*Math.tanh(z/4));
  return curves.map(line=>line.map(([x,y])=>{
   const q=Math.max(0,Math.min(width-1,x)),a=Math.floor(q),b=Math.min(width-1,a+1);
   return [x,y+correction[a]+(q-a)*(correction[b]-correction[a])];
  }));
 }
}
