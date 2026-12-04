// Complete noisy pair ranges -> planar classical MDS; align both possible
// handednesses to the causal pose proposal. No vehicle is fixed after t=1.
const copy=rows=>rows.map(row=>row.slice());
const center=rows=>[0,1].map(k=>rows.reduce((s,p)=>s+p[k],0)/rows.length);
function eigen(input){
  const a=copy(input),n=a.length,v=Array.from({length:n},(_,i)=>Array.from({length:n},(_,j)=>Number(i===j)));
  for(let sweep=0;sweep<40;sweep++){
    let largest=0;
    for(let p=0;p<n;p++)for(let q=p+1;q<n;q++){
      const h=a[p][q];largest=Math.max(largest,Math.abs(h));
      if(Math.abs(h)<1e-11)continue;
      const angle=.5*Math.atan2(2*h,a[q][q]-a[p][p]),c=Math.cos(angle),s=Math.sin(angle);
      const pp=a[p][p],qq=a[q][q];
      a[p][p]=c*c*pp-2*c*s*h+s*s*qq;a[q][q]=s*s*pp+2*c*s*h+c*c*qq;a[p][q]=a[q][p]=0;
      for(let k=0;k<n;k++){
        if(k!==p&&k!==q){
          const u=a[k][p],z=a[k][q];a[k][p]=a[p][k]=c*u-s*z;a[k][q]=a[q][k]=s*u+c*z;
        }
        const u=v[k][p],z=v[k][q];v[k][p]=c*u-s*z;v[k][q]=s*u+c*z;
      }
    }
    if(largest<1e-9)break;
  }
  const order=Array.from({length:n},(_,i)=>i).sort((i,j)=>a[j][j]-a[i][i]).slice(0,2);
  return v.map(row=>order.map(k=>row[k]*Math.sqrt(Math.max(0,a[k][k]))));
}
function alignedMds(prior,ranges,anchor){
  const n=prior.length,D=Array.from({length:n},()=>Array(n).fill(0));
  for(const {i,j,dHat} of ranges)D[i-1][j-1]=D[j-1][i-1]=Math.max(0,dHat)**2;
  const means=D.map(row=>row.reduce((s,x)=>s+x,0)/n),mean=means.reduce((s,x)=>s+x,0)/n;
  const shape=eigen(D.map((row,i)=>row.map((v,j)=>-.5*(v-means[i]-means[j]+mean))));
  const origin=anchor?prior[0]:center(prior),zero=anchor?shape[0]:[0,0];
  let best,minimum=Infinity;
  for(const flip of [1,-1]){
    let c=0,s=0;
    for(let i=0;i<n;i++){
      const x=shape[i][0]-zero[0],y=flip*(shape[i][1]-zero[1]),px=prior[i][0]-origin[0],py=prior[i][1]-origin[1];
      c+=x*px+y*py;s+=x*py-y*px;
    }
    const angle=Math.atan2(s,c),cc=Math.cos(angle),ss=Math.sin(angle);
    const trial=shape.map(p=>{const x=p[0]-zero[0],y=flip*(p[1]-zero[1]);return [origin[0]+cc*x-ss*y,origin[1]+ss*x+cc*y];});
    const loss=trial.reduce((z,p,i)=>z+(p[0]-prior[i][0])**2+(p[1]-prior[i][1])**2,0);
    if(loss<minimum){minimum=loss;best=trial;}
  }
  return best;
}
function solve(h,b){
  const n=h.length,l=Array.from({length:n},()=>Array(n).fill(0)),out=copy(b);
  for(let i=0;i<n;i++)for(let j=0;j<=i;j++){
    let x=h[i][j];for(let k=0;k<j;k++)x-=l[i][k]*l[j][k];
    l[i][j]=i===j?Math.sqrt(Math.max(1e-12,x)):x/l[j][j];
  }
  for(let a=0;a<2;a++){
    for(let i=0;i<n;i++){for(let j=0;j<i;j++)out[i][a]-=l[i][j]*out[j][a];out[i][a]/=l[i][i];}
    for(let i=n-1;i>=0;i--){for(let j=i+1;j<n;j++)out[i][a]-=l[j][i]*out[j][a];out[i][a]/=l[i][i];}
  }
  return out;
}
export function recoverRangeShape(prior,ranges,{first=false,sd=.4,priorSD=.8}={}){
  const n=prior.length,complete=ranges.length===n*(n-1)/2;
  if(!ranges.length)return copy(prior);
  let points=complete?alignedMds(prior,ranges,first):copy(prior);
  if(priorSD===null)return points;
  const precision=(sd/priorSD)**2;
  for(let it=0;it<8;it++){
    const H=Array.from({length:n},(_,i)=>Array.from({length:n},(_,j)=>i===j?precision:0));
    const b=prior.map(p=>p.map(v=>precision*v));
    for(const {i:u,j:v,dHat} of ranges){
      const i=u-1,j=v-1,x=points[i][0]-points[j][0],y=points[i][1]-points[j][1],d=Math.max(1e-8,Math.hypot(x,y));
      const rho=Math.max(dHat,0),w=1/Math.hypot(1,(d-rho)/sd),f=w*rho/d;
      H[i][i]+=w;H[j][j]+=w;H[i][j]-=w;H[j][i]-=w;
      b[i][0]+=f*x;b[j][0]-=f*x;b[i][1]+=f*y;b[j][1]-=f*y;
    }
    points=solve(H,b);
    if(first){const dx=prior[0][0]-points[0][0],dy=prior[0][1]-points[0][1];points=points.map(([x,y])=>[x+dx,y+dy]);}
  }
  return points;
}
