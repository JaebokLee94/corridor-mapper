// Causal graph regression for an upper-wall survey. All coordinates/ranges use m.
// Inputs are T0 vehicle positions and current positive reflected lengths (no direct links).
const affine=(x,layer)=>layer.w.map((row,i)=>row.reduce((sum,w,j)=>sum+w*x[j],layer.b[i]));
const relu=x=>x.map(v=>Math.max(0,v));
const average=rows=>rows[0].map((_,i)=>rows.reduce((s,v)=>s+v[i],0)/rows.length);
function gru(x,h,w){
 const a=affine(x,{w:w.weight_ih_l0,b:w.bias_ih_l0}),b=affine(h,{w:w.weight_hh_l0,b:w.bias_hh_l0});
 const n=h.length;
 return h.map((old,k)=>{
  const r=1/(1+Math.exp(-a[k]-b[k])),z=1/(1+Math.exp(-a[n+k]-b[n+k]));
  return z*old+(1-z)*Math.tanh(a[2*n+k]+r*b[2*n+k]);
 });
}
export class EchoGraphMotion{
 constructor(w){this.w=w;this.h=[];this.history=[];this.t=0;}
 step(wire,edges){
  if(!this.starts){
   this.starts=wire.slamKnownStarts.map(p=>p.slice());
   this.h=this.starts.map(()=>Array(this.w.gru.weight_hh_l0[0].length).fill(0));this.first=edges;
  }
  this.history.push(edges);if(this.history.length>31)this.history.shift();
  const time=this.t/99,w=this.w,starts=this.starts;
  const nodes=starts.map(([xi,yi],i)=>{
   const rows=[];
   for(let j=0;j<starts.length;j++)if(i!==j){
    const [xj,yj]=starts[j],m=edges[i][j],r=m[0],ok=m[4]>0;
    const apparent=(yi+yj+Math.sqrt(Math.max(0,r*r-(xi-xj)**2)))/2;
    const f=[r/35,Math.min(m[4],5)/4,+ok,ok?apparent/25:0];
    for(const lag of [1,4,12,30,99]){
     const past=lag===99?this.first:this.history[Math.max(0,this.history.length-1-lag)];
     const p=past[i][j],pv=p[4]>0;
     f.push(ok&&pv?(r-p[0])/(2+Math.sqrt(lag)):0,+pv,p[0]/40);
    }
    f.push(xi/4-1,yi/25,(xj-xi)/6,(yj-yi)/14,yj/25,time);
    rows.push(relu(affine(f.map(a=>Math.max(-9,Math.min(9,a))),w.edge)));
   }
   return relu(affine([...average(rows),...rows[0].map((_,k)=>Math.max(...rows.map(v=>v[k])))],w.node));
  });
  const group=average(nodes);
  this.h=nodes.map((h,i)=>gru([...h,...group],this.h[i],w.gru));const shared=average(this.h);
  const offset=this.h.map(h=>affine(relu(affine([...h,...shared],w.head)),w.out).map(v=>8*Math.tanh(v)));
  this.initial??=offset;
  const raw=starts.map(([xi,yi],i)=>{
   let shift=0,k=0;
   for(let p=1;p<=4;p++)for(let a=0;a<=2;a++)shift+=w.prior[k++]*time**p*(xi/4-1)**a;
   return [xi+shift+offset[i][0]-this.initial[i][0],yi+offset[i][1]-this.initial[i][1]];
  });
  const reported=this.t?raw.map(([x,y],i)=>[this.previous[i][0]+Math.max(.02,x-this.raw[i][0]),y]):starts.map(p=>p.slice());
  this.previous=reported;this.raw=raw;this.t++;return reported;
 }
}
