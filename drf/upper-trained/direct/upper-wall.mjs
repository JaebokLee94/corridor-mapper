const clip=(x,a,b)=>Math.max(a,Math.min(b,x));
const relu=z=>z.map(v=>Math.max(v,0));
function linear(v,p){return p.w.map((row,i)=>{let y=p.b[i];for(let k=0;k<row.length;k++)y+=row[k]*v[k];return y;});}
const xmin=0,nx=101,kmax=24,sds=[1.5,4,10,24];
export class UpperWallReadout{
 constructor(startCenter,weights,decodeModes){
  this.decodeModes=decodeModes;
  this.c=startCenter.slice();this.m=weights;this.top=new Float64Array(nx*kmax).fill(-1000);this.count=new Uint32Array(nx);this.sums=new Float64Array(nx*16);
 }
 observe(poses,edges){
  const {c,top,count,sums}=this;
  for(let i=0;i<poses.length;i++)for(let j=i+1;j<poses.length;j++){
   const [r,,n]=edges[i][j];if(!n)continue;
   const [xa,ya0]=poses[i],[xb,yb0]=poses[j],ya=ya0-c[1],yb=yb0-c[1],dx=xb-xa,dy=yb-ya,d2=dx*dx+dy*dy;
   if(r*r<=d2)continue;
   const sx=Math.max(.001,(r*r-dy*dy)/4),mx=(xa+xb)/2,my=(ya+yb)/2,beta=dx*dy/(4*sx),span=r*Math.sqrt(r*r-d2)/(4*Math.sqrt(sx));
   const h=my+.5*Math.sqrt(Math.max(.001,r*r-dx*dx)),cx=(xa*(h-yb)+xb*(h-ya))/Math.max(.001,2*h-ya-yb);
   for(let g=0;g<nx;g++){
    const x=xmin+g,u=x-mx,rad=1-u*u/sx,k=g*kmax;
    if(rad>=0){
     const val=my+beta*u+span*Math.sqrt(rad);count[g]++;
     if(val>top[k+kmax-1]){let a=k+kmax-1;while(a>k&&val>top[a-1]){top[a]=top[a-1];a--;}top[a]=val;}
    }
    const du=x-cx;
    for(let kd=0;kd<4;kd++){
     const w=Math.exp(-.5*(du/sds[kd])**2),q=g*16+4*kd;
     sums[q]+=w;sums[q+1]+=w*h;sums[q+2]+=w*h*h;sums[q+3]+=w*du;
    }
   }
  }
 }
 curves(){
  const {c,m,top,count,sums}=this;const means=[];
  let code=Array.from({length:nx},(_,g)=>{
   const b=g*16,center=clip((sums[b+13]+.1*(m.prior[g]-c[1]))/(sums[b+12]+.1),-80,100);means.push(center);
   const z=[0,1,3,7,15,23].map(k=>top[g*24+k]>-999?clip((top[g*24+k]-center)/5,-8,8):0);z.push(Math.log1p(count[g])/7);
   for(let j=0;j<4;j++){const q=b+4*j,w=sums[q],ww=Math.max(1e-6,w),h=sums[q+1]/ww;
    z.push(Math.log1p(w)/7,clip((h-center)/5,-8,8),Math.min(24,Math.sqrt(Math.max(0,sums[q+2]/ww-h*h)+1e-5))/4,clip(sums[q+3]/(sds[j]*ww),-5,5));
   }
   z.push(center/24,(m.prior[g]-c[1]-center)/15,c[1]/20,(g-50)/50);return relu(linear(z,m.first));
  });
  for(const [k,d] of [1,3,7,13].entries()){
   const layer=m.convs[k];code=code.map((r,j)=>{
    const a=code[Math.max(0,j-d)],b=code[Math.min(nx-1,j+d)];
    const inp=[];for(let z=0;z<r.length;z++)inp.push(a[z],r[z],b[z]);
    return linear(inp,layer).map((v,i)=>r[i]+.5*Math.max(0,v));
   });
  }
  const lines=[];let segment=[];this.profile=[];
  const values=code.map(v=>linear(v,m.last));
  const modes=this.decodeModes?this.decodeModes(values,means):null;
  for(let i=0;i<nx;i++){const u=values[i],xy=[xmin+i,modes ? c[1]+modes[i][0] : c[1]+means[i]+5*u[0]],confidence=modes?modes[i][1]:1/(1+Math.exp(-u[1]));
   this.profile.push([xy[0],xy[1],confidence]);
   if(confidence>=(m.cut??0))segment.push(xy);else{if(segment.length>1)lines.push(segment);segment=[];}
  }
  if(segment.length>1)lines.push(segment);return lines;
 }
}
