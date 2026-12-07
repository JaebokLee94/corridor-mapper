import {NX,NY,Y0,DY} from './hough-decode.mjs';
const directions=Array.from({length:13},(_,j)=>{
 const slope=(j-6)/5,tx=1/Math.hypot(1,slope);
 return {slope,tx,ty:slope*tx,nx:-slope*tx,ny:tx};
});
function stamp(grid,acc,cx,cy,slope,factor){
 const ix=Math.round(cx);
 for(let x=Math.max(0,ix-3);x<=Math.min(NX-1,ix+3);x++){
  const dx=x-cx,fy=(cy+slope*dx-Y0)/DY,y0=Math.floor(fy),frac=fy-y0,w=1-Math.abs(dx)/4.1;
  for(let k=0;k<acc.length;k++){
   const a=grid[acc[k]],m=w*factor[k];
   if(y0>=0&&y0<NY)a[x*NY+y0]+=m*(1-frac);
   if(y0+1>=0&&y0+1<NY)a[x*NY+y0+1]+=m*frac;
  }
 }
}
function blur(a,k){
 const integral=new Float64Array((NX+1)*(NY+1)),out=new Float32Array(a.length),m=NY+1,d=(k-1)/2;
 for(let x=0;x<NX;x++){let row=0;for(let y=0;y<NY;y++){row+=a[x*NY+y];integral[(x+1)*m+y+1]=integral[x*m+y+1]+row;}}
 for(let x=0;x<NX;x++)for(let y=0;y<NY;y++){
  const l=Math.max(0,x-d),r=Math.min(NX,x+d+1),b=Math.max(0,y-d),u=Math.min(NY,y+d+1);
  out[x*NY+y]=(integral[r*m+u]-integral[r*m+b]-integral[l*m+u]+integral[l*m+b])/(k*k);
 }
 return out;
}
export class RayVotes{
 constructor(weights){this.w=weights;this.t=0;this.history=[];this.grid=Array.from({length:21},()=>new Float64Array(NX*NY));}
 observe(positions,edges){
  const pairs=[];
  for(let i=0;i<positions.length;i++)for(let j=i+1;j<positions.length;j++){
   const a=positions[i],b=positions[j],[r,r2,count]=edges[i][j];
   pairs.push({a,b,r,r2,count,d2:(a[0]-b[0])**2+(a[1]-b[1])**2});
  }
  const phase=7*(this.t<5?0:this.t<22?1:2);this.t++;
  for(const [k,dir] of directions.entries()){
   const {slope,tx,ty,nx,ny}=dir;
   const lines=pairs.map(p=>({...p,ua:p.a[0]*tx+p.a[1]*ty,ub:p.b[0]*tx+p.b[1]*ty,
    va:p.a[0]*nx+p.a[1]*ny,vb:p.b[0]*nx+p.b[1]*ny}));
   for(const [idx,p] of lines.entries())for(let rank=0;rank<Math.min(2,p.count);rank++){
    const r=rank?p.r2:p.r,rad=r*r-(p.ua-p.ub)**2;if(rad<=0)continue;
    const rho=.5*(p.va+p.vb+Math.sqrt(rad)),ha=rho-p.va,hb=rho-p.vb;if(ha<=0||hb<=0)continue;
    const u=(p.ua*hb+p.ub*ha)/(ha+hb),cx=rho*nx+u*tx,cy=rho*ny+u*ty;
    if(cx < -4 || cx > NX+3)continue;
    let temporal=0,nPast=.01;
    for(const lag of [2,5,10]){
     const old=this.history.at(-lag)?.[idx];if(!old?.count)continue;
     const h1=rho-old.a[0]*nx-old.a[1]*ny,h2=rho-old.b[0]*nx-old.b[1]*ny;if(h1<=0 || h2<=0)continue;
     const expected=Math.sqrt(Math.max(.01,old.d2+4*h1*h2));
     const delta=Math.min(Math.abs(expected-old.r),Math.abs(expected-old.r2));
     temporal+=Math.exp(-.5*(delta/(.65+.075*lag))**2);nPast++;
    }
    temporal/=nPast;
    let spatial=0,mass=.01;
    for(const other of lines){
     if(other===p||!other.count)continue;
     const h1=rho-other.va,h2=rho-other.vb;if(h1<=0||h2<=0)continue;
     const u2=(other.ua*h2+other.ub*h1)/(h1+h2),du=Math.abs(u2-u);
     const w=Math.exp(-.5*(du/7)**2),expected=Math.sqrt(Math.max(.01,other.d2+4*h1*h2));
     const d=Math.min(Math.abs(expected-other.r),Math.abs(expected-other.r2));
     mass+=w;spatial+=w*Math.exp(-.5*(d/(.7+.025*du*du))**2);
    }
    spatial/=mass;
    if(rank)stamp(this.grid,[phase+6],cx,cy,slope,[.2+.4*(temporal+spatial)]);
    else stamp(this.grid,[phase+Math.min(2,Math.floor(k/5)),phase+3,phase+4,phase+5],
       cx,cy,slope,[1,temporal,spatial,temporal*spatial]);
   }
  }
  this.history.push(pairs);if(this.history.length>10)this.history.shift();
 }
 featureRows(){
  const all=[0,7,14].map(s=>this.grid[s].map((v,i)=>v+this.grid[s+1][i]+this.grid[s+2][i]));
  const channels=[];
  for(const width of [1,3,7,15])for(const a of all)channels.push(width===1?a:blur(a,width));
  channels.push(...this.grid.map(a=>blur(a,3)));
  return channels.map(arr=>arr.map(v=>Math.log1p(Math.max(0,v))/3));
 }
}
