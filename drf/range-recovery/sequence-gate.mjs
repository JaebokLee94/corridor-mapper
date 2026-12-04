import {linear,mean} from './causal-refinement.mjs';

const bounded=x=>Math.max(-7,Math.min(7,x));
const past=(buf,lag,current)=>buf.length?buf[Math.max(0,buf.length-lag)]:current;
const store=(buf,x,limit)=>{buf.push(x);if(buf.length>limit)buf.shift();};
// Paired range observations retain their own temporal histories before pooling.
// No preset, wall name, driver identifier or absolute position is an input.
export class SequenceGate {
 constructor(w,direct){this.w=w;this.direct=direct;this.hist=[];this.edgeLayers=[[],[],[],[]];this.fleetLayers=[[],[]];}
 weight(wire,starts,n){
  const rows=[],pairs=[],D=new Map();
  if(this.direct)for(const {i,j,dHat} of wire.slamDirectRanges??[])D.set((i-1)*n+j-1,dHat);
  const paths=new Map(wire.configs.map(c=>[(c.i-1)*n+c.j-1,c.paths]));
  for(let i=0;i<n;i++)for(let j=i+1;j<n;j++){
   const id=i*n+j,v=(paths.get(id)??[]).map(p=>p.dHat).filter(x=>x>0&&Number.isFinite(x)).sort((a,b)=>a-b);
   rows.push([v.length,v[0]??0,v[1]??v[0]??0,v[Math.floor((v.length-1)/2)]??0,v.at(-1)??0,this.direct?(D.get(id)??0):0]);pairs.push([i,j]);
  }
  if(!this.first)this.first=rows;
  const w=this.w;
  let h=rows.map((r,k)=>{
   const [i,j]=pairs[k],x=r.map((v,z)=>v/[4,36,36,36,36,24][z]);
   for(const prev of [...[1,4,12].map(l=>past(this.hist,l,rows)),this.first])for(let z=0;z<6;z++)x.push((r[z]-prev[k][z])/[3,8,8,8,8,6][z]);
   if(this.direct)x.push(this.first[k][5]/24,0);
   else x.push(Math.abs(starts[i][0]-starts[j][0])/18,Math.abs(starts[i][1]-starts[j][1])/9);
   return linear(w,'enc',x.map(bounded),Math.tanh);
  });
  store(this.hist,rows,12);
  for(const [k,lag] of [1,4,10,20].entries()){
   const hist=this.edgeLayers[k],a=past(hist,lag,h),b=past(hist,2*lag,h),old=h;
   h=h.map((x,i)=>linear(w,'blocks.'+k,[...x,...a[i],...b[i]],Math.tanh).map((v,j)=>x[j]+.5*v));store(hist,old,2*lag);
  }
  const avg=mean(h),top=avg.map((_,k)=>Math.max(...h.map(x=>x[k]))),sd=avg.map((v,k)=>Math.sqrt(h.reduce((a,x)=>a+(x[k]-v)**2,0)/h.length));
  let fleet=linear(w,'pool',[...avg,...top,...sd],Math.tanh);
  for(const [k,lag] of [4,12].entries()){
   const hist=this.fleetLayers[k],old=fleet;
   const a=past(hist,lag,fleet),b=past(hist,2*lag,fleet);
   fleet=linear(w,'final.'+k,[...fleet,...a,...b],Math.tanh).map((v,j)=>old[j]+.5*v);store(hist,old,2*lag);
  }
  return 1/(1+Math.exp(-linear(w,'head',fleet)[0]));
 }
}
