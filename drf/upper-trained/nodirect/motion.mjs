// Deployable upper-wall receiver. Every update reads a single surveyed/echo
// packet and keeps causal feature histories. No simulator or scorer imports.
import motionWeights from './regional.mjs';

const clip=(x,a,b)=>Math.max(a,Math.min(b,x));
const mean=rows=>rows[0].map((_,k)=>rows.reduce((sum,row)=>sum+row[k],0)/rows.length);
const relu=z=>z.map(v=>Math.max(v,0));
function linear(v,p){return p.w.map((row,i)=>{let y=p.b[i];for(let k=0;k<row.length;k++)y+=row[k]*v[k];return y;});}
export function edgeRows(wire,n){
 const by=new Map();
 for(const c of wire.configs??[]){
  const i=Math.min(c.i,c.j)-1,j=Math.max(c.i,c.j)-1;if(i<0||j>=n||i===j)continue;
  const z=(c.paths??[]).map(p=>p.dHat).filter(d=>Number.isFinite(d)&&d>0).sort((a,b)=>a-b);
  by.set(i*n+j,[z[0]??0,z[1]??z[0]??0,z.length]);
 }
 return Array.from({length:n},(_,i)=>Array.from({length:n},(_,j)=>by.get(Math.min(i,j)*n+Math.max(i,j))??[0,0,0]));
}
export class UpperMotion{
 constructor(starts,weights=motionWeights){this.s=starts.map(p=>p.slice());this.n=starts.length;this.m=weights;this.center=mean(starts);this.sign=this.center[0]<=weights.mid?1:-1;
 this.canon=starts.map(([x,y])=>[(x-weights.mid)*this.sign,y]);this.canonCenter=mean(this.canon);
 this.basis=starts.map(([x,y])=>[1,(x-this.center[0])*this.sign/8,(y-this.center[1])/8,Math.abs(this.center[0]-weights.mid)/30,this.center[1]/12]);this.obs=[];this.layers=Array.from({length:5},()=>[]);this.total=starts.map(()=>[0,0]);this.heard=false;}
 step(edges){
  const {canon:s,n,m}=this;const idx=this.obs.length;this.obs.push(edges);
  const priorAt=t=>this.basis.map((b,i)=>this.s[i].map((v,k)=>v+(k?1:this.sign)*b.reduce((sum,a,j)=>sum+a*m.prior[Math.min(99,t)][j][k],0)));
  const prior=priorAt(idx),prev=priorAt(Math.max(0,idx-1));
  const h0=s.map((p,i)=>{
   const codes=[];for(let j=0;j<n;j++)if(i!==j){
    const [r,second,num]=edges[i][j],valid=num>0,dx=s[j][0]-p[0],dy=s[j][1]-p[1];if(valid)this.heard=true;
    const ht=.5*Math.sqrt(Math.max(0,r*r-dx*dx))+.5*(p[1]+s[j][1])-this.canonCenter[1];
    const z=[r/40,valid?(second-r)/8:0,Math.min(5,num)/3,+valid,valid?ht/30:0];
    for(const k of [1,4,12,32,0]){
     const old=this.obs[k?Math.max(0,idx-k):0][i][j],ok=valid&&old[2]>0;z.push(ok?(r-old[0])/(k?Math.sqrt(k):3):0,+ok);
    }
    z.push((p[0]-this.canonCenter[0])/12,(p[1]-this.canonCenter[1])/12,dx/15,dy/15,Math.hypot(dx,dy)/20);
    const input=z.map(z=>clip(z,-6,6));input.push((prior[i][0]-m.mid)*this.sign/50,prior[i][1]/18,clip((prior[i][0]-prev[i][0])*this.sign,-3,3),Math.min(99,idx)/99);
    codes.push(relu(linear(input,m.edge)));
   }
   const mx=codes[0].map((_,k)=>Math.max(...codes.map(r=>r[k])));
   return relu(linear([...mean(codes),...mx],m.node));
  });
  let h=h0;
  for(const [i,L] of [1,3,8,19,39].entries()){
   const history=this.layers[i];history.push(h);const a=history[Math.max(0,history.length-1-L)],g=mean(a);
   h=h.map((x,j)=>relu(linear([...x,...a[j],...g],m.temporal[i])).map((v,k)=>x[k]+.5*v));
   if(history.length>L+1)history.shift();
  }
  const g=mean(h),f=h.map(r=>linear(relu(linear([...r,...g],m.head)),m.out).map(Math.tanh));
  const c=f.map(z=>this.heard?[20*z[2],7*z[3]]:[0,0]);
  if(idx===0)this.c0=c;
  return s.map((p,i)=>{for(let k=0;k<2;k++)if(idx&&this.heard)this.total[i][k]+=f[i][k]*(k?.4:.7);
   return prior[i].map((v,k)=>v+(k?1:this.sign)*(this.total[i][k]+c[i][k]-this.c0[i][k]));
  });
 }
}
