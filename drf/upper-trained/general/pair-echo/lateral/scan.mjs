// Each row is a bistatic observation. At the upper extremum of its ellipse,
// the vertical offset is sqrt(rho² - dx²)/2 and the horizontal offset
// is dx*dy/(4*height). Units are metres in the original survey frame.
const clamp=(x,lo,hi)=>Math.max(lo,Math.min(hi,x));
const avg=xs=>xs.reduce((s,x)=>s+x,0)/Math.max(1,xs.length);
const zeros=n=>new Float64Array(n);
const width=61, grid=2, xmin=-10;
const at=(x)=>Math.round((x-xmin)/grid);

export class ScanRegistration {
 constructor(n) {
  this.n=n;
  const size=n*(n-1)/2+1;
  this.mass=Array.from({length:size},()=>zeros(width));
  this.sum=Array.from({length:size},()=>zeros(width));
  this.lastEdge=size-1;
  this.history=[];
  this.common=0;this.perVehicle=zeros(n);
 }
 height(k,bin){
  if(bin<0||bin>=width)return null;
  const mass=this.mass[this.lastEdge][bin]-this.mass[k][bin];
  return mass>.3 ? (this.sum[this.lastEdge][bin]-this.sum[k][bin])/mass : null;
 }
 step(wire,base){
  const n=this.n,t=wire.t,hx=[],edges=[],incident=Array.from({length:n},()=>[]);
  let pairs=0,active=0;
  for(const row of wire.configs){
   const i=Math.min(row.i,row.j)-1,j=Math.max(row.i,row.j)-1;
   const k=i*(2*n-i-1)/2+j-i-1;
   const paths=row.paths.map(p=>p.dHat).filter(Number.isFinite);
   pairs+=paths.length;
   if(!paths.length)continue;
   const rho=Math.min(...paths),dx=base[j][0]-base[i][0],dy=base[j][1]-base[i][1];
   const hh=(rho*rho-dx*dx)/4;if(hh<4)continue;
   const h=Math.sqrt(hh),x=(base[i][0]+base[j][0])/2+dx*dy/(4*h),y=(base[i][1]+base[j][1])/2+h;
   const bin=at(x),l=this.height(k,bin-1),r=this.height(k,bin+1);
   const mid=this.height(k,bin);
   let m=0,innov=0;
   if(l!==null&&r!==null&&mid!==null){
    m=clamp((r-l)/(2*grid),-2.5,2.5);
    innov=clamp(y-mid-m*(x-(xmin+bin*grid)),-10,10);active++;
   }
   const edge={i,j,k,x,y,rho,bin,m,innov,dx,h};
   edges.push(edge);incident[i].push(edge);incident[j].push(edge);hx.push(y);
  }
  // Leave each pair's own past echoes out of the local map. First fit a
  // common displacement, then one damped Jacobi step for vehicle offsets.
  let b=0,a=2.0;
  const numer=zeros(n),denom=zeros(n);
  for(const e of edges){
   if(!e.m)continue;
   const w=1/Math.max(1,Math.abs(e.innov)/1.8);
   b+=w*e.m*e.innov;a+=w*e.m**2;
   const left=e.m/2-e.dx/(4*e.h),right=e.m/2+e.dx/(4*e.h);
   for(const [v,g] of [[e.i,left],[e.j,right]]){
    numer[v]+=w*g*e.innov;denom[v]+=w*g*g;
   }
  }
  this.common=.8*this.common+.2*clamp(b/a,-5,5);
  this.perVehicle=this.perVehicle.map((v,i)=>.8*v+.2*clamp(numer[i]/(1.3+denom[i]),-5,5));
  for(const e of edges){
   for(let j=Math.max(0,e.bin-1);j<=Math.min(width-1,e.bin+1);j++){
    const w=Math.exp(-.5*((xmin+j*grid-e.x)/1.75)**2);
    for(const k of [e.k,this.lastEdge]){this.mass[k][j]+=w;this.sum[k][j]+=w*e.y;}
   }
  }
  const cx=avg(base.map(p=>p[0])),cy=avg(base.map(p=>p[1]));
  const snap={x:base.map(p=>p[0]),y:base.map(p=>p[1]),cx,cy,h:avg(hx),rho:incident.map(es=>avg(es.map(e=>e.rho)))};
  this.initial??=snap;
  const ago=n=>this.history.at(-Math.min(n,this.history.length))??snap;
  const globalSpread=[Math.max(...snap.x)-Math.min(...snap.x),Math.max(...snap.y)-Math.min(...snap.y)];
  const features=base.map(([x,y],i)=>{
   const es=incident[i],local=snap.rho[i],h=avg(es.map(e=>e.y));
   const f=[(t-1)/99,Math.sin(Math.PI*(t-1)/99),n/10,i===0?1:0,x/100,y/25,(x-cx)/14,(y-cy)/14,(x-this.initial.x[i]) /96,
    (cx-this.initial.cx-(t-1)*.94)/16,this.initial.x[i]/8,this.initial.y[i]/24,globalSpread[0]/25,globalSpread[1]/25,
    pairs/(1+n*(n-1)/2),active/(1+edges.length),local/70,h/25,snap.h/25,(local-this.initial.rho[i])/30,
    this.common/4,this.perVehicle[i]/4,avg(es.map(e=>e.innov))/4,avg(es.map(e=>Math.abs(e.innov)))/4,avg(es.map(e=>e.m)),avg(es.map(e=>e.m*e.m))];
   for(const lag of [1,4,12,28]){
    const q=ago(lag),scale=Math.sqrt(lag);
    f.push((x-q.x[i])/lag,(y-q.y[i])/scale,(cx-q.cx)/lag,(local-q.rho[i])/scale,(snap.h-q.h)/scale);
   }
   return f.map(v=>clamp(v,-8,8));
  });
  this.history.push(snap);if(this.history.length>28)this.history.shift();
  return {features,common:this.common,individual:Array.from(this.perVehicle)};
 }
}
