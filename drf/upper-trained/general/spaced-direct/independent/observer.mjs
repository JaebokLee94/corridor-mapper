// Shared causal correction for the V1-only Direct receiver. Pair indices identify
// endpoints. Every feature uses the current packet, native current poses, the V1
// survey or past state. No wall, route label or true vehicle speed enters it.
const mean = values => values.reduce((sum, x) => sum + x, 0) / values.length;
const averagePose = p => [mean(p.map(q => q[0])), mean(p.map(q => q[1]))];
const subtract = (a,b) => a.map((x,i) => x-b[i]);

export class DirectFeatures {
 constructor(n) { this.n=n; this.history=[]; this.seen=new Map(); }
 step(wire,base) {
  const n=this.n,t=wire.t-1,ctr=averagePose(base),offset=base.map(q=>subtract(q,ctr));
  if(!t){this.anchor=wire.slamAnchorStart.slice();this.start=base;this.origin=ctr;}
  const keyFor=(a,b)=>Math.min(a,b)*n+Math.max(a,b);
  const configs=new Map(wire.configs.map(c=>[keyFor(c.i,c.j),c.paths]));
  const incident=Array.from({length:n},()=>[]),all=[];
  for(const c of wire.slamDirectRanges){
   const key=keyFor(c.i,c.j),d=c.dHat,r=(configs.get(key)??[]).map(p=>p.dHat).filter(v=>v>0&&Number.isFinite(v));
   const e=r.length?Math.min(...r):(this.seen.get(key)??0);
   if(r.length)this.seen.set(key,e);
   const obs=[d/16,e/45,Math.sqrt(Math.max(0,e*e-d*d))/45,+(r.length>0),Math.min(4,r.length)/4,r.length?(Math.max(...r)-e)/25:0];
   const i=c.i-1,j=c.j-1;all.push(obs);incident[i].push([j,obs]);incident[j].push([i,obs]);
  }
  const pool=values=>Array.from({length:6},(_,k)=>mean(values.map(r=>r[k])));
  const total=pool(all),extras=incident.map(es=>{
   const obs=es.map(q=>q[1]),v1=es.find(q=>q[0]===0)?.[1]??Array(6).fill(0);
   return [...pool(obs),...v1.slice(0,4),Math.min(...obs.map(v=>v[1])),Math.max(...obs.map(v=>v[1]))];
  });
  const snap={base,ctr,offset,total,extras};
  if(!t)this.first=snap;
  const ago=k=>this.history.at(-Math.min(this.history.length,k))??snap;
  const features=base.map(([x,y],i)=>{
   const [rx,ry]=offset[i],sx=this.start[i][0],sy=this.start[i][1];
   const f=[t/99,Math.sin(t*Math.PI/99),n/10,+(i===0),this.anchor[0]/10,this.anchor[1]/24,
    (sx-this.anchor[0])/12,(sy-this.anchor[1])/12,rx/10,ry/10,x/100,y/25,(x-sx)/95,(y-sy)/10,
    (ctr[0]-this.origin[0]-t*.94)/14,(ctr[1]-this.origin[1])/12,...total,...extras[i]];
   for(const [k,div] of [[1,1],[5,4],[16,10],[38,20]]){
    const s=ago(k);f.push((x-s.base[i][0])/div,(y-s.base[i][1])/div,(rx-s.offset[i][0])/div,(ry-s.offset[i][1])/div,
      (total[0]-s.total[0])*3,(total[1]-s.total[1])*3,(extras[i][0]-s.extras[i][0])*3,(extras[i][1]-s.extras[i][1])*3);
   }
   f.push(...subtract(total,this.first.total),...subtract(extras[i],this.first.extras[i]));
   return f.map(v=>Math.max(-6,Math.min(6,v)));
  });
  this.history.push(snap);if(this.history.length>38)this.history.shift();return features;
 }
}

function affine(layer,input) {
 return layer.b.map((bias,i)=>layer.w[i].reduce((value,a,j)=>value+a*input[j],bias));
}
const silu=x=>x/(1+Math.exp(-x));

export class DirectObserver {
 constructor(n,weights,policy){this.n=n;this.features=new DirectFeatures(n);this.w=weights;this.policy=policy;}
 step(wire,base) {
  if((!this.features.first&&wire.t!==1)||base.some(p=>!p)||this.disabled||wire.slamDirectRanges?.length!==this.n*(this.n-1)/2){this.disabled=true;return base;}
  const features=this.features.step(wire,base),w=this.w,policy=this.policy;
  this.current=features;
  const scaled=features.map(row=>row.map((v,i)=>(v-w.mean[i])*w.invstd[i]));
  let rows=scaled;
  if(w.encoder){
   const hidden=scaled.map(x=>affine(w.encoder[1],affine(w.encoder[0],x).map(silu)).map(silu));
   const avg=hidden[0].map((_,i)=>mean(hidden.map(v=>v[i])));
   const max=hidden[0].map((_,i)=>Math.max(...hidden.map(v=>v[i])));
   rows=hidden.map(z=>[...z,...avg,...max]);
  }
  const errors=rows.map(row=>{
   let x=row;
   for(const [i,layer] of w.layers.entries()){x=affine(layer,x);if(i<w.layers.length-1)x=x.map(silu);}
   return x;
  });
  const cc=averagePose(errors);
  let out=base.map(([x,y],i)=>[x+policy.relative*(errors[i][0]-cc[0])+policy.commonX*cc[0],y+policy.relative*(errors[i][1]-cc[1])+policy.commonY*cc[1]]);
  for(let iteration=0;policy.project&&iteration<(policy.iterations??1);iteration++){
   const grad=out.map(()=>[0,0]);for(const {i,j,dHat} of wire.slamDirectRanges){
    const d=subtract(out[i-1],out[j-1]),len=Math.hypot(...d),q=(dHat-len)/(len+.02);
    for(let k=0;k<2;k++){grad[i-1][k]+=q*d[k];grad[j-1][k]-=q*d[k];}
   }
   out=out.map((p,i)=>p.map((v,k)=>v+policy.project*grad[i][k]/(this.n-1)));
  }
  if(wire.t===1)out[0]=wire.slamAnchorStart.slice();
  if(this.last)out=out.map(([x,y],i)=>[Math.max(x,this.last[i][0]+.0001),y]);
  this.last=out;return out;
 }
}

// Local height head. Predict wall samples within ±6m around a receiver only
// when at least one incident echo was observed in the current frame. A flat
// upper reflector gives the coarse height y + sqrt(R² - D²)/2. The MLP
// estimates residual height using only translation-invariant range geometry.
export class LocalWall {
 constructor(n,w){this.w=w;this.sum=new Float64Array(101);this.mass=new Float64Array(101);}
 observe(wire,base,features) {
  if(!features)return;
  const w=this.w;
  for(let i=0;i<base.length;i++){
   const f=features[i];if(f[25]<=0)continue;
   let v=w.indices.map((j,k)=>(f[j]-w.mean[k])*w.invstd[k]);
   for(const [k,l] of w.layers.entries()){v=affine(l,v);if(k<w.layers.length-1)v=v.map(silu);}
   const [x,y]=base[i],zero=y+22.5*f[24];
   for(let k=Math.max(0,Math.ceil(x-6));k<=Math.min(100,Math.floor(x+6));k++){
    const dx=k-x,s=(dx+6)/3,j=Math.max(0,Math.min(3,Math.floor(s))),a=s-j;
    const wt=Math.exp(-.5*(dx/3.8)**2);
    this.sum[k]+=wt*(zero+6*((1-a)*v[j]+a*v[j+1]));this.mass[k]+=wt;
   }
  }
 }
 curves(){
  const out=[];let f=[];for(let k=0;k<101;k++){
   if(this.mass[k]>.1)f.push([k,this.sum[k]/this.mass[k]]);
   else {if(f.length>1)out.push(f);f=[];}
  }
  if(f.length>1)out.push(f);return out;
 }
}
