// Surveyed starts (metres) and causal pair ranges -> vehicle world positions.
// A single fitted forward speed is the no-return prior. Echo corrections are
// permutation-equivariant in vehicle IDs. No route index or time table is used.
import {flowFeatures} from './flow-features.mjs';
import {heightFeatures} from './height-features.mjs';
const mean=rows=>rows[0].map((_,k)=>rows.reduce((s,row)=>s+row[k],0)/rows.length);
const relu=values=>values.map(x=>Math.max(0,x));
function linear(x,w){return w.w.map((row,i)=>row.reduce((s,weight,k)=>s+weight*x[k],w.b[i]));}
export function edgeRows(wire,n){
 const rows=Array.from({length:n},()=>Array.from({length:n},()=>[0,0,0]));
 for(const c of wire.configs){const i=c.i-1,j=c.j-1;
  const d=c.paths.map(p=>p.dHat).filter(v=>Number.isFinite(v)&&v>0).sort((a,b)=>a-b);
  if(d.length)rows[i][j]=rows[j][i]=[d[0],d[1]??d[0],d.length];
 }return rows;
}
export class UpperMotion{
 constructor(starts,weights){this.starts=starts.map(p=>p.slice());this.w=weights;this.n=starts.length;this.center=mean(starts);
  this.geometry={buffer:[]};this.flowHistory=[];this.t=0;this.obs=[];this.hidden=starts.map(()=>Array(64).fill(0));this.total=starts.map(()=>[0,0]);this.heard=false;}
 step(e){
  const n=this.n,s=this.starts,m=this.w,t=this.t++;this.first??=e;this.obs.push(e);if(this.obs.length>33)this.obs.shift();
  const heights=heightFeatures(s,e,this.geometry);
  const clock=m.edge.w[0].length>=40;
  const flow=m.edge.w[0].length===58?flowFeatures(s,e,this.flowHistory):null;
  const neighbors=s.map((_,i)=>s.map((p,j)=>j).filter(j=>j!==i));
  const z=s.map((p,i)=>{const hit=neighbors[i].filter(j=>e[i][j][2]>0).length/(n-1);
   return neighbors[i].map(j=>{const other=s[j],dx=other[0]-p[0],dy=other[1]-p[1],[r,r2,count]=e[i][j],ok=count>0;
    this.heard||=ok;const ht=.5*Math.sqrt(Math.max(0,r*r-dx*dx))+.5*(p[1]+other[1])-this.center[1];
    const terms=[r/40,ok?(r2-r)/8:0,Math.min(5,count)/3,+ok,ok?ht/30:0];
    for(const L of [1,4,12,32,0]){const v=L?this.obs[Math.max(0,this.obs.length-1-L)][i][j]:this.first[i][j],both=ok&&v[2]>0;
     terms.push(both?(r-v[0])/(L?Math.sqrt(L):3):0,+both);}
    terms.push((p[0]-this.center[0])/12,(p[1]-this.center[1])/12,dx/15,dy/15,Math.hypot(dx,dy)/20);
    const input=terms.map(x=>Math.max(-6,Math.min(6,x)));
    input.push(Math.min(6,this.first[i][j][0]/40),+(this.first[i][j][2]>0),hit,p[1]/20);
    input.push(...heights[i],...heights[j].slice(0,5));
    if(clock)input.push(t/99,Math.log1p(t)/4.60517);
    if(flow)input.push(...flow[i][j]);
    return relu(linear(input,m.edge));
   });
  });
  const pool=rows=>[...mean(rows),...rows[0].map((_,k)=>Math.max(...rows.map(row=>row[k])))];
  let h=z.map(rows=>relu(linear(pool(rows),m.node)));
  const shared=mean(h),g=m.gru;
  // PyTorch GRU reset/update/new matrices are packed in that order. Update
  // each vehicle only after reading the previous state of that vehicle.
  h=h.map((v,i)=>{
   const old=this.hidden[i],input=linear([...v,...shared],{w:g.weight_ih_l0,b:g.bias_ih_l0});
   const state=linear(old,{w:g.weight_hh_l0,b:g.bias_hh_l0});
   return old.map((prev,k)=>{
    const reset=1/(1+Math.exp(-input[k]-state[k])),update=1/(1+Math.exp(-input[64+k]-state[64+k]));
    const candidate=Math.tanh(input[128+k]+reset*state[128+k]);return (1-update)*candidate+update*prev;
   });
  });
  this.hidden=h;
  const global=mean(h),f=h.map(row=>linear(relu(linear([...row,...global],m.head)),m.out).map(Math.tanh));
  const c=f.map(row=>this.heard?[(clock?15:14)*row[2],(clock?12:9)*row[3]]:[0,0]);
  this.c0??=c;this.previousCorrection??=c;
  const positions=s.map((p,i)=>{
   if(!t)return p.slice();
   const speed=m.speed[0]+m.speed[1]*(p[0]-10);
   const dx=(this.heard?(clock?.25:.75)*f[i][0]:0)+c[i][0]-this.previousCorrection[i][0];
   this.total[i][0]+=Math.max(.015,speed+dx);
   this.total[i][1]+=(this.heard?(clock?.2:.5)*f[i][1]:0);
   return [p[0]+this.total[i][0],p[1]+this.total[i][1]+c[i][1]-this.c0[i][1]];
  });
  this.previousCorrection=c;
  return positions;
 }
}
