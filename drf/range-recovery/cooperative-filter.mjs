// World-frame 2-D fleet information filter. Previous wall patches provide
// predicted bistatic ranges. Unknown patch assignments are marginalized per echo;
// a uniform clutter term limits the influence of large innovations.
export function patches(curves,spacing=1.5){
  const out=[];
  for(const line of curves){
    if(line.length<2)continue;
    let a=line[0];
    for(let k=1;k<line.length;k++){
      const b=line[k],dx=b[0]-a[0],dy=b[1]-a[1],len=Math.hypot(dx,dy);
      if(len<1e-5||(len<spacing&&k<line.length-1))continue;
      out.push([a[0],a[1],dx/len,dy/len,len]);a=b;
    }
  }
  return out;
}
function hit(pa,pb,patch){
  const [x,y,ux,uy,len]=patch,nx=-uy,ny=ux;
  const ax=pa[0]-x,ay=pa[1]-y,bx=pb[0]-x,by=pb[1]-y;
  const ha=ax*nx+ay*ny,hb=bx*nx+by*ny;
  if(ha*hb<=0)return;
  const ta=ax*ux+ay*uy,tb=bx*ux+by*uy;
  const foot=(ta*hb+tb*ha)/(ha+hb);
  if(foot<0||foot>len)return;
  const along=ta-tb,across=ha+hb,r=Math.hypot(along,across);
  if(r<1e-7)return;
  return {r,j:[(along*ux+across*nx)/r,(along*uy+across*ny)/r,(-along*ux+across*nx)/r,(-along*uy+across*ny)/r]};
}
function echoInformation(poses,configs,wall,sigmaD=.4){
  const n=2*poses.length,h=new Float64Array(n*n),b=new Float64Array(n);
  function add(i,j,gradient,error,weight){
    const ix=[2*i,2*i+1,2*j,2*j+1];
    for(let a=0;a<4;a++){const w=weight*gradient[a];b[ix[a]]+=w*error;
      for(let k=0;k<4;k++)h[ix[a]*n+ix[k]]+=w*gradient[k];}
  }
  const sd=Math.max(.75,2.5*sigmaD);
  for(const {i,j,paths} of configs){
    if(!wall.length||!paths.length)continue;
    const predictions=[];
    for(const patch of wall){const pred=hit(poses[i-1],poses[j-1],patch);if(pred)predictions.push(pred);}
    for(const {dHat} of paths){
      if(!(dHat>0))continue;
      const associations=[];let sum=.3;
      for(const pred of predictions){
        const err=dHat-pred.r;if(Math.abs(err)>3*sd)continue;
        const w=Math.exp(-.5*(err/sd)**2);
        sum+=w;associations.push([pred,err,w]);
      }
      for(const [pred,err,w] of associations)add(i-1,j-1,pred.j,err,w/sum/Math.sqrt(paths.length));
    }
  }
  return {h,b};
}
function spdSolve(A,b){
  const n=b.length,L=new Float64Array(n*n),x=Float64Array.from(b);
  for(let i=0;i<n;i++){
    for(let j=0;j<=i;j++){let s=A[i*n+j];for(let k=0;k<j;k++)s-=L[i*n+k]*L[j*n+k];
      L[i*n+j]=i===j?Math.sqrt(Math.max(1e-12,s)):s/L[j*n+j];}
    for(let k=0;k<i;k++)x[i]-=L[i*n+k]*x[k];x[i]/=L[i*n+i];
  }
  for(let i=n-1;i>=0;i--){for(let j=i+1;j<n;j++)x[i]-=L[j*n+i]*x[j];x[i]/=L[i*n+i];}
  return x;
}
export class CooperativeFilter{
  constructor(options){this.o=options;this.last=null;this.vel=null;this.wall=[];this.lastMap=null;}
  step(wire,baseline,heard){
    const {estimatedPoses:p,curves}=baseline;
    if(!p||p.length!==this.o.vehicles)return p;
    const q=p.flat(),n=q.length,o=this.o;
    const echo=echoInformation(p,wire.configs,this.wall,o.sigmaD);
    const k=heard&&this.last?o.motion:0;
    const A=Float64Array.from(echo.h,(h,i)=>o.echo*h+(i%(n+1)===0?1+k:0));
    const b=Float64Array.from(q,(v,i)=>o.echo*echo.b[i]+(k?k*(this.last[i]+this.vel[i]-v):0));
    if(wire.t===1){
      // All vehicle starts are surveyed in this receiver. Pin the full world frame.
      for(let i=0;i<n;i++){for(let j=0;j<n;j++){A[i*n+j]=0;A[j*n+i]=0;}A[i*n+i]=1;b[i]=0;}
    }
    const delta=spdSolve(A,b);
    const out=q.map((v,i)=>v+Math.max(-3,Math.min(3,delta[i])));
    if(this.last){for(let i=0;i<n;i++)this.vel[i]=o.velocity*this.vel[i]+(1-o.velocity)*(out[i]-this.last[i]);}
    else this.vel=q.map(()=>0);
    this.last=out;
    // Never condition the current range on a wall fitted with the same packet.
    if(curves!==this.lastMap){this.wall=patches(curves);this.lastMap=curves;}
    return p.map((_,i)=>[out[2*i],out[2*i+1]]);
  }
}
