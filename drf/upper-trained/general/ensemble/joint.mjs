import model from './weights.mjs';
const sigmoid=x=>1/(1+Math.exp(-x));
const silu=a=>a.map(x=>x*sigmoid(x));
function linear(w,b,x){return w.map((row,i)=>row.reduce((v,a,j)=>v+a*x[j],b[i]));}
const layer=(name,x)=>linear(model[name+'.weight'],model[name+'.bias'],x);
const add=(v,w)=>v.map((x,i)=>x+w[i]);
const scale=(v,x)=>v.map(q=>q*x);
const mean=points=>scale(points.reduce(add,Array(points[0].length).fill(0)),1/points.length);
const clamp=(x,a,b)=>Math.max(a,Math.min(b,x));
function gru(x,last){
 const a=linear(model['temporal.weight_ih_l0'],model['temporal.bias_ih_l0'],x);
 const b=linear(model['temporal.weight_hh_l0'],model['temporal.bias_hh_l0'],last),n=last.length;
 return last.map((h,j)=>{const r=sigmoid(a[j]+b[j]),z=sigmoid(a[n+j]+b[n+j]),v=Math.tanh(a[2*n+j]+r*b[2*n+j]);return (1-z)*v+z*h;});
}
function wallCurve(points){
 const lo=Math.max(0,Math.ceil(Math.min(...points.map(p=>p[0])))),hi=Math.min(100,Math.floor(Math.max(...points.map(p=>p[0])))),curve=[];
 for(let x=lo;x<=hi;x+=.5){
  let den=0,num=0;for(const [a,y,wt] of points){const w=wt*Math.exp(-.5*((x-a)/1.25)**2);den+=w;num+=y*w;}
  curve.push([x,num/Math.max(den,1e-12)]);
 }
 return [curve];
}
/** Weights trained jointly for both survey contracts. Links indexed by 1-based vehicle IDs.
 * Output absolute positions [V,2] (m) and estimated wall geometry using prefix data only. */
export function createRecovery({mode,vehicles:n,finalT=100}){
 const direct=mode==='spline-slam-range',pairs=[];
 for(let i=0;i<n;i++)for(let j=i+1;j<n;j++)pairs.push([i,j]);
 const states=Array.from({length:n},()=>Array(56).fill(0)),scans=[];
 let previous,starts,anchor,survey,y0,positions,observedSum=0,observedCount=0,curves=[],lastT=0;
 return {step(w){
  if(w.t!==++lastT)throw Error('Expected consecutive online packets');
  if(w.t===1){
   anchor=(direct?w.slamAnchorStart:w.slamKnownStarts[0]).slice();
   starts=direct?Array.from({length:n},()=>anchor.slice()):w.slamKnownStarts.map(q=>q.slice());
  }
  const cfg=new Map(w.configs.map(c=>[[Math.min(c.i,c.j),Math.max(c.i,c.j)].join(','),c.paths]));
  const distances=direct?new Map((w.slamDirectRanges??[]).map(c=>[[Math.min(c.i,c.j),Math.max(c.i,c.j)].join(','),c.dHat])):null;
  const offset=starts.map(([x,y])=>[x-anchor[0],y-anchor[1]]);
  const feats=pairs.map(([i,j],k)=>{
   const key=[i+1,j+1].join(','),e=(cfg.get(key)??[]).map(p=>p.dHat).sort((a,b)=>a-b),first=e[0]??0;
   const d=direct?(distances.get(key)??0):Math.hypot(offset[i][0]-offset[j][0],offset[i][1]-offset[j][1]);
   const visible=Number(e.length>0),h=.5*Math.sqrt(Math.max(.01,first*first-d*d))*visible;
   const delta=previous&&visible&&previous[k].visible?clamp(first-previous[k].first,-6,6):0;
   const dr=previous?clamp(d-previous[k].d,-4,4):0;
   return {d,visible,first,h,vec:[first/55,(e[Math.min(1,e.length-1)]??0)/55,(e.at(-1)??0)/55,Math.min(e.length,6)/4,visible,delta/3,d/14,dr,h/30,Number(i===0),Number(direct),(offset[i][1]+offset[j][1])/15,(offset[i][0]+offset[j][0])/15]};
  });
  previous=feats;
  const incident=Array.from({length:n},()=>Array(20).fill(0));
  for(let k=0;k<pairs.length;k++){
   const h=silu(layer('edge.2',silu(layer('edge.0',feats[k].vec))));
   for(const i of pairs[k])for(let j=0;j<h.length;j++)incident[i][j]+=h[j]/(n-1);
  }
  const pooled=mean(incident);
  const z=incident.map((inc,i)=>gru([...inc,...pooled,offset[i][0]/10,offset[i][1]/10,anchor[0]/15,anchor[1]/15,Number(i===0),Number(direct),Number(n===10)],states[i]));
  z.forEach((v,i)=>states[i]=v);
  const q=z.map(v=>layer('position.2',silu(layer('position.0',v))));
  if(w.t===1){
   const pos=q.map(v=>[8*Math.tanh(v[0]),12*Math.tanh(v[1])]);
   survey=direct?pos.map(([x,y])=>[anchor[0]+x-pos[0][0],anchor[1]+y-pos[0][1]]):starts.map(q=>q.slice());
   survey[0]=anchor.slice();y0=q.map(v=>Math.tanh(v[3]));
  }
  positions=q.map((v,i)=>[w.t===1?survey[i][0]:positions[i][0]+.06+1.9*sigmoid(v[2]),
    survey[i][1]+12*(Math.tanh(v[3])-y0[i])]);
  let total=0,count=0;
  feats.forEach(({visible,h},k)=>{if(visible){const [i,j]=pairs[k];total+=h+(positions[i][1]+positions[j][1])/2;count++;}});
  observedSum+=total;observedCount+=count;
  const acc=observedSum/Math.max(1,observedCount),base=count?total/count:acc;
  const residual=layer('wall.2',silu(layer('wall.0',[...mean(z),base/30,acc/30]))),x=mean(positions)[0];
  [-8,-4,0,4,8].forEach((dx,j)=>scans.push([x+dx,base+8*residual[j],[.2,.62,1,.62,.2][j]]));
  if(w.t===1||(w.t-1)%8===0||w.t===finalT)curves=wallCurve(scans);
  return {estimatedPoses:positions.map(p=>p.slice()),curves};
 }};
}
