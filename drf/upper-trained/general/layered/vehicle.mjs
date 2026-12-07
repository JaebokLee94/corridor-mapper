import {fillMissingLinks} from './link-geometry.mjs';
import {startupHypotheses,fieldFlow} from './registration.mjs';
// A single conditional graph for survey-only and range-aided localization.
// Each update is O(V² (edgeWidth×features + GRUWidth²/V)) and retains
// 26 measured pair packets. The Direct first-frame geometry is anchor-relative.
const average=rows=>rows[0].map((_,k)=>rows.reduce((s,v)=>s+v[k],0)/rows.length);
const affine=(row,l)=>l.w.map((w,j)=>w.reduce((a,v,k)=>a+v*row[k],l.b[j]));
const relu=row=>row.map(v=>Math.max(0,v)),clip=v=>Math.max(-8,Math.min(8,v));
export function observations(w,n,direct){
 const z=Array.from({length:n},()=>Array.from({length:n},()=>[0,0,0,0,0,0,0]));
 for(const l of w.configs){const i=l.i-1,j=l.j-1,rs=l.paths.map(p=>p.dHat).filter(r=>Number.isFinite(r)&&r>0).sort((a,b)=>a-b);
  if(!rs.length)continue;
  z[i][j]=z[j][i]=[rs[0],rs[1]??rs[0],rs.at(-1),rs.reduce((a,b)=>a+b,0)/rs.length,rs.length,0,0];
 }
 if(direct)for(const l of w.slamDirectRanges??[]){
  const i=l.i-1,j=l.j-1;if(i===j||!z[i]?.[j]||!Number.isFinite(l.dHat))continue;
  z[i][j][5]=z[j][i][5]=l.dHat;z[i][j][6]=z[j][i][6]=1;
 }
 return z;
}
function gauge(ds){
 const n=ds.length,a=ds[0],far=a.indexOf(Math.max(...a)),L=Math.max(.01,a[far]);
 const u=a.map((v,i)=>(v*v+L*L-ds[far][i]**2)/(2*L));u[0]=0;
 const v=a.map((r,i)=>Math.sqrt(Math.max(0,r*r-u[i]*u[i]))),k=v.indexOf(Math.max(...v));
 return u.map((x,i)=>{
  const pos=Math.hypot(x-u[k],v[i]-v[k]),neg=Math.hypot(x-u[k],v[i]+v[k]);
  return [x,Math.abs(pos-ds[k][i])<=Math.abs(neg-ds[k][i])?v[i]:-v[i]];
 });
}
function recurrent(v,old,g){
 const a=affine(v,{w:g.weight_ih_l0,b:g.bias_ih_l0}),b=affine(old,{w:g.weight_hh_l0,b:g.bias_hh_l0}),d=old.length;
 return old.map((p,k)=>{
  const r=1/(1+Math.exp(-a[k]-b[k])),z=1/(1+Math.exp(-a[d+k]-b[d+k]));
  return z*p+(1-z)*Math.tanh(a[2*d+k]+r*b[2*d+k]);
 });
}
export class LayeredVehicle{
 constructor(weights,n,direct,kind){this.w=weights;this.n=n;this.direct=direct;this.kind=kind;
  this.t=0;this.heard=false;this.history=[];this.fields=[];this.states=Array.from({length:n},()=>Array(64).fill(0));}
 step(w,edges){
  const d=this.direct,n=this.n,zero=this.t===0;
  if(d)fillMissingLinks(edges,this.report,gauge);
  if(zero){
   this.anchor=(d?w.slamAnchorStart:w.slamKnownStarts?.[0])?.slice();
   if(!this.anchor || !this.anchor.every(Number.isFinite))throw new TypeError('Missing surveyed anchor');
   const s=d?null:w.slamKnownStarts;
   if(!d && (!Array.isArray(s)||s.length!==n||s.some(p=>p.length!==2||!p.every(Number.isFinite))))throw new TypeError('Missing start survey');
   this.distance=edges.map((row,i)=>row.map((v,j)=>d?v[5]:Math.hypot(s[i][0]-s[j][0],s[i][1]-s[j][1])));
   this.local=d?gauge(this.distance):s.map(p=>[p[0]-this.anchor[0],p[1]-this.anchor[1]]);
   this.hypotheses=this.w.edge.w[0].length===64?(d?startupHypotheses(edges,this.local,this.anchor,this.kind):this.local.map(p=>[...p,0,0,0])):null;
   this.first=edges;this.starts=s?.map(p=>p.slice());
  }
  this.history.push(edges);if(this.history.length>26)this.history.shift();
  const flow=this.w.edge.w[0].length>=59?fieldFlow(this.local,edges,this.kind,this.fields):null;
  const h=this.local.map((a,i)=>{
   const rows=[];
   for(let j=0;j<n;j++)if(j!==i){
    const b=this.local[j],e=edges[i][j],o=this.first[i][j],valid=e[4]>0,dr=d?e[5]:this.distance[i][j],d0=this.distance[i][j];
    const ht=valid?.5*Math.sqrt(Math.max(0,e[0]**2-dr**2)):0,h0=o[4]?.5*Math.sqrt(Math.max(0,o[0]**2-d0**2)):0;
    const feat=[e[0]/30,(e[1]-e[0])/15,(e[2]-e[0])/30,(e[3]-e[0])/15,Math.min(8,e[4])/3,+valid,ht/20,(ht-h0)/8,dr/18,o[0]/30,+(o[4]>0),(dr-d0)/8];
    this.heard||=valid||(d&&dr>0);
    for(const lag of [1,4,12,25]){
     const p=this.history[Math.max(0,this.history.length-1-lag)][i][j],ok=valid&&p[4]>0;
     feat.push(ok?(e[0]-p[0])/Math.sqrt(lag):0,+ok,d?(dr-p[5])/Math.sqrt(lag):0);
    }
    feat.push(a[0]/12,a[1]/12,(b[0]-a[0])/12,(b[1]-a[1])/12,this.anchor[0]/20,this.anchor[1]/20,+(i===0),+(j===0));
    for(const k of ['upper','lower','both','straight'])feat.push(+(this.kind===k));
    feat.push(+d,this.t/99);if(flow)feat.push(...flow[i][j]);if(this.hypotheses)feat.push(...this.hypotheses[i].map(v=>v/10));
    rows.push(relu(affine(feat.map(clip),this.w.edge)));
   }
   return relu(affine([...average(rows),...rows[0].map((_,k)=>Math.max(...rows.map(r=>r[k])))],this.w.node));
  });
  const g=average(h),z=h.map(v=>[...v,...g]);
  if(zero){
   this.report=(d?z.map((v,i)=>i===0?this.anchor.slice():affine(relu(affine(v,this.w.initHead)),this.w.start).map((a,k)=>this.anchor[k]+(this.hypotheses?.[i][k]??0)+16*Math.tanh(a))):this.starts);
  }
  this.states=z.map((v,i)=>recurrent(v,this.states[i],this.w.gru));
  const meanState=average(this.states);
  const out=this.states.map(v=>affine(relu(affine([...v,...meanState],this.w.head)),this.w.out).map(a=>this.heard?Math.tanh(a):0));
  const c=out.map(v=>[13*v[0],14*v[1]]);
  if(!zero)this.report=this.report.map(([x,y],i)=>{
   const v=out[i],dx=Math.max(.015,this.w.speed+.3*v[2]+c[i][0]-this.previous[i][0]),dy=c[i][1]-this.previous[i][1];
   return [x+dx,y+(this.kind==='straight'?(d?dy:0):.75*v[3]+dy)];
  });
  this.t++;this.previous=c;return this.report.map(p=>p.slice());
 }
}
