// One scene, one surveyed world frame. The density grid has 101 x 111 cells,
// measured in metres (x spacing 1, y spacing .55). Each update consumes only
// the current verified world proposal and unordered positive reflected ranges.
import {decode,NX,NY,Y0,DY} from './hough-decode.mjs';
export const range=(n)=>Array.from({length:n},(_,i)=>i);
export const linear=(a,p)=>p.w.map((w,j)=>w.reduce((v,wk,k)=>v+wk*a[k],p.b[j]));
const clamp=(v,a,b)=>Math.max(a,Math.min(b,v));
const sig=v=>1/(1+Math.exp(-v)),silu=v=>v*sig(v);
function blur(a,k){
 const s=new Float64Array((NX+1)*(NY+1)),out=new Float32Array(a.length),m=NY+1,d=(k-1)/2;
 for(let x=0;x<NX;x++){let row=0;for(let y=0;y<NY;y++){row+=a[x*NY+y];s[(x+1)*m+y+1]=s[x*m+y+1]+row;}}
 for(let x=0;x<NX;x++)for(let y=0;y<NY;y++){const l=Math.max(0,x-d),r=Math.min(NX,x+d+1),b=Math.max(0,y-d),u=Math.min(NY,y+d+1);
 out[x*NY+y]=(s[r*m+u]-s[r*m+b]-s[l*m+u]+s[l*m+b])/(k*k);}
 return out;
}
export class PlaneWall{
 constructor(weights,n){this.w=weights;this.power=n===3?8:10;this.decay=n===3?2.4:4;this.raster=new Float64Array(NX*NY);this.t=0;}
 observe(q,edges){
  const t=this.t++,n=q.length,pairs=[];for(let i=0;i<n;i++)for(let j=i+1;j<n;j++){const [r,r2,k]=edges[i][j];if(k)pairs.push({a:q[i],b:q[j],r,r2,k});}
  for(let l=0;l<17;l++){
   const slope=-1.2+.15*l,tx=1/Math.sqrt(1+slope*slope),ty=tx*slope,nx=-ty,ny=tx;
   const project=(p,x,y)=>p[0]*x+p[1]*y;
   const lines=pairs.map(p=>({...p,ua:project(p.a,tx,ty),ub:project(p.b,tx,ty),va:project(p.a,nx,ny),vb:project(p.b,nx,ny),d2:(p.a[0]-p.b[0])**2+(p.a[1]-p.b[1])**2}));
   for(const a of lines){const rad=a.r*a.r-(a.ua-a.ub)**2;if(rad<=0)continue;
    const rho=(a.va+a.vb+Math.sqrt(rad))/2,ha=rho-a.va,hb=rho-a.vb;if(ha<=0||hb<=0)continue;
    const cu=(a.ua*hb+a.ub*ha)/(ha+hb),x=rho*nx+cu*tx,y=rho*ny+cu*ty;
    const f=[slope,a.r/40,(a.r2-a.r)/8,Math.min(5,a.k)/3,(x-50)/50,y/30,Math.abs(a.a[0]-a.b[0])/15,
    Math.abs(a.a[1]-a.b[1])/12,t/99,1/(1+t),(x-(a.a[0]+a.b[0])/2)/15,(y-(a.a[1]+a.b[1])/2)/25];
    const bns=Array.from({length:3},()=>[0,0,0,0]);
    for(const other of lines){if(other===a)continue;const u=rho-other.va,v=rho-other.vb;if(u<=0||v<=0)continue;
     const dx=Math.abs((other.ua*v+other.ub*u)/(u+v)-cu),resid=Math.abs(Math.sqrt(Math.max(.01,other.d2+4*u*v))-other.r);
     for(const [k,sc] of [3,8,20].entries()){const w=Math.exp(-.5*(dx/sc)**2);bns[k][0]+=w;
     for(const [z,sd] of [.45,1.2,3].entries())bns[k][z+1]+=w*Math.exp(-.5*(resid/(sd+.02*dx*dx))**2);}
    }
    for(const z of bns)f.push(Math.log1p(z[0])/3,z[1]/(z[0]+.01),z[2]/(z[0]+.01),z[3]/(z[0]+.01));
    let h=linear(f.map(v=>clamp(v,-8,8)),this.w[0]).map(silu);h=linear(h,this.w[1]).map(silu);
    const mass=sig(linear(h,this.w[2])[0])**this.power/(1+.5*t)**this.decay;
    for(let off=-6;off<=6;off++){const xx=Math.round(x)+off;if(xx<0||xx>=NX)continue;
     const dx=xx-x,jreal=(y+slope*dx-Y0)/DY,j=Math.floor(jreal),frac=jreal-j;
     const w=mass*(1-Math.abs(dx)/7);
     if(j>=0&&j<NY)this.raster[xx*NY+j]+=w*(1-frac);
     if(j+1>=0&&j+1<NY)this.raster[xx*NY+j+1]+=w*frac;}
   }
  }
 }
 density(){return blur(this.raster,3);}
 curves(){const den=this.density(),peak=Math.max(...den);if(!peak)return [];const profile=decode(den.map(a=>Math.log(a/peak+1e-6)),.45,0).profile;
 const sums=range(NX).map(x=>den.slice(x*NY,(x+1)*NY).reduce((s,a)=>s+a,0)),threshold=.07*Math.max(...sums);
 const curves=[];let line=[];for(const [x,y] of profile){if(sums[x]>=threshold)line.push([x,y]);else{if(line.length>1)curves.push(line);line=[];}}if(line.length>1)curves.push(line);return curves;}
}
export class HoughWall{
 constructor(weights){this.w=weights;this.t=0;this.g=Array.from({length:9},()=>new Float64Array(NX*NY));}
 observe(q,edges){
  const t=this.t++,n=q.length,phase=t<5?0:t<22?1:2;
  for(let i=0;i<n;i++)for(let j=i+1;j<n;j++){
   const [r,,count]=edges[i][j];if(!count)continue;
   const a=q[i],b=q[j];
   for(let l=0;l<13;l++){const sl=-1.2+.2*l,tx=1/Math.sqrt(1+sl*sl),ty=sl*tx,nx=-ty,ny=tx;
    const ua=a[0]*tx+a[1]*ty,ub=b[0]*tx+b[1]*ty,va=a[0]*nx+a[1]*ny,vb=b[0]*nx+b[1]*ny,rad=r*r-(ua-ub)**2;
    if(rad<=0)continue;const rho=(va+vb+Math.sqrt(rad))/2,ha=rho-va,hb=rho-vb;if(ha<=0||hb<=0)continue;
    const tang=(ua*hb+ub*ha)/(ha+hb),cx=rho*nx+tang*tx,cy=rho*ny+tang*ty,acc=this.g[3*phase+Math.min(2,Math.floor(l/5))];
    for(let off=-3;off<=3;off++){const xx=Math.round(cx)+off;if(xx<0||xx>=NX)continue;
      const dx=xx-cx,y=(cy+sl*dx-Y0)/DY,iy=Math.floor(y),f=y-iy,w=1-Math.abs(dx)/4.1;
      if(iy>=0&&iy<NY)acc[xx*NY+iy]+=w*(1-f);if(iy+1>=0&&iy+1<NY)acc[xx*NY+iy+1]+=w*f;
    }
   }
  }
 }
 featureRows(){
 const groups=range(3).map(g=>this.g[3*g].map((v,i)=>v+this.g[3*g+1][i]+this.g[3*g+2][i]));
 const channels=[];for(const width of [1,3,7,15])for(const a of groups)channels.push(width===1?a:blur(a,width));
 channels.push(...this.g.map(a=>blur(a,3)));
 return channels.map(a=>a.map(v=>Math.log1p(Math.max(0,v))/3));
 }
 curves(){
 const rows=this.featureRows();
 const ww=this.w,logits=new Float32Array(NX*NY),f=new Float64Array(22),h=new Float64Array(24),jout=new Float64Array(16);
 const run=(f,layer,out,relu)=>{for(let j=0;j<out.length;j++){const row=layer.w[j];let v=layer.b[j];for(let k=0;k<row.length;k++)v+=row[k]*f[k];
 out[j]=relu?Math.max(0,v):v;}};
 for(let i=0;i<logits.length;i++){for(let k=0;k<21;k++)f[k]=rows[k][i];f[21]=(Y0+i%NY*DY)/25-1;run(f,ww.enc,h,true);run(h,ww.enc2,jout,true);
 let z=ww.out.b[0];for(let j=0;j<jout.length;j++)z+=jout[j]*ww.out.w[0][j];logits[i]=z;}
 return decode(logits,1,.12).curves;
 }
}
