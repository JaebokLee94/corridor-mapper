// Two unknown walls, independent tangents. For each measured pair with two
// returns, both possible upper/lower assignments are retained until their
// predicted wall heights can be compared to the static prefix map.
const clip=(x,a,b)=>Math.max(a,Math.min(b,x));
function contact(a,b,r,side,m){
 const h=Math.hypot(1,m),nx=-m/h,ny=1/h,ua=ny*a[0]-nx*a[1],ub=ny*b[0]-nx*b[1],d=ua-ub;
 if(r<=Math.abs(d))return null;
 const va=nx*a[0]+ny*a[1],vb=nx*b[0]+ny*b[1],c=(va+vb+side*Math.sqrt(r*r-d*d))/2;
 const A=c-va,B=c-vb;if(A*B<=0)return null;
 const u=(B*ua+A*ub)/(A+B);
 return {x:nx*c+ny*u,y:ny*c-nx*u};
}
function sample(layer,x,step){
 const u=x/step,k=Math.floor(u),a=layer.get(k),b=layer.get(k+1);
 if(a!==undefined&&b!==undefined)return a+(b-a)*(u-k);
 return a??b??layer.get(k-1)??layer.get(k+2);
}
function slope(layer,x,step){
 const left=sample(layer,x-1.5*step,step),right=sample(layer,x+1.5*step,step);
 return left!==undefined&&right!==undefined?clip((right-left)/(3*step),-.95,.95):0;
}
function merge(points,step){
 const cells=new Map();
 for(const {x,y,w} of points){
  for(let k=Math.ceil(x/step-1.75);k<=Math.floor(x/step+1.75);k++){
   const q=w*Math.exp(-.72*(k-x/step)**2);let bin=cells.get(k);if(!bin){bin=[];cells.set(k,bin);}bin.push({y,w:q});}
 }
 const layer=new Map();
 for(const [k,bin] of cells){
  if(bin.length<3)continue;bin.sort((a,b)=>a.y-b.y);let mass=0,best=0,ii=0,jj=0,l=0;
  for(let r=0;r<bin.length;r++){
   mass+=bin[r].w;while(bin[r].y-bin[l].y>1.6)mass-=bin[l++].w;
   if(mass>best){best=mass;ii=l;jj=r;}
  }
  if(best<1)continue;let sy=0;for(let u=ii;u<=jj;u++)sy+=bin[u].w*bin[u].y;layer.set(k,sy/best);
 }
 return layer;
}
function inverse(records,step,initial){
 let layers=[new Map(),new Map()],score=0;
 for(let it=0;it<5;it++){
  const points=[[],[]];score=0;
  for(const {a,b,r,s,t} of records){
   const mid=(a[0]+b[0])/2,slopes=layers.map(l=>slope(l,mid,step)),candidates=[];
   for(const orientation of [0,1]){
    const lower=contact(a,b,orientation?r:s,-1,slopes[0]),upper=contact(a,b,orientation?s:r,1,slopes[1]);
    if(!lower||!upper)continue;
    let loss=0,count=0;
    if(it){for(const [k,p] of [lower,upper].entries()){
      const y=sample(layers[k],p.x,step);if(y!==undefined){loss+=Math.log1p(((y-p.y)/.75)**2);count++;}
      else loss+=2;
    }}else loss=orientation===initial?0:1;
    candidates.push({orientation,lower,upper,loss,count});
   }
   if(!candidates.length)continue;candidates.sort((a,b)=>a.loss-b.loss);
   const best=candidates[0],other=candidates[1],uncertain=it&&other?1/(1+Math.exp((best.loss-other.loss)*1.1)):1;
   for(const [k,p] of [best.lower,best.upper].entries())points[k].push({...p,w:(t===1?2:1)*uncertain});
   if(it&&other&&uncertain<.94){for(const [k,p] of [other.lower,other.upper].entries())points[k].push({...p,w:.5*(1-uncertain)});}
   score+=Math.min(8,best.loss);
  }
  layers=points.map(p=>merge(p,step));
 }
 return {layers,score:score/Math.max(1,records.length)};
}
export class PairedAssociationMap{
 constructor({step=1.5}={}){this.step=step;this.events=[];}
 observe(frame){
  const seen=frame.links.filter(e=>e.paths.length),doubles=seen.filter(e=>e.paths.length===2);
  const valid=doubles.length>=Math.max(2,.55*seen.length);
  this.events.push(valid?doubles.map(({i,j,paths:[r,s]})=>({a:frame.poses[i].slice(),b:frame.poses[j].slice(),r,s,t:frame.t})):[]);
 }
 curves(base){
  const stride=Math.max(1,Math.ceil(this.events.length/24));
  const entries=this.events.filter((e,i)=>e.length&&(i===0||i===this.events.length-1||i%stride===0));
  if(entries.length<3||entries.length<.43*(this.events.length/stride))return base;
  const records=entries.flat(),branches=[inverse(records,this.step,0),inverse(records,this.step,1)].sort((a,b)=>a.score-b.score);
  const {layers,score}=branches[0];
  if(score>4.0)return base;
  const keys=[...layers[0].keys()].filter(k=>layers[1].has(k)&&layers[1].get(k)-layers[0].get(k)>3).sort((a,b)=>a-b);
  const dual=[];let pair=[[],[]],last=-Infinity;
  const finish=()=>{if(pair[0].length>=3)dual.push(...pair);pair=[[],[]];};
  for(const k of keys){if(k>last+1||pair[0].length&&layers.some((s,i)=>Math.abs(s.get(k)-pair[i].at(-1)[1])>this.step*1.6))finish();
   for(let i=0;i<2;i++)pair[i].push([k*this.step,layers[i].get(k)]);last=k;}
  finish();if(!dual.length)return base;
  const result=dual.slice();for(const line of base){let part=[];
   for(const p of line){const covered=dual.some((c,k)=>!(k%2)&&p[0]>=c[0][0]&&p[0]<=c.at(-1)[0]);
    if(covered){if(part.length>1)result.push(part);part=[];}else part.push(p);}
   if(part.length>1)result.push(part);}
  return result;
 }
}
