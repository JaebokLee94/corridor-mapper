import {linear,mean,swish} from './causal-refinement.mjs';
import {measuredShape} from './gauge-head.mjs';

const diff=(x,y,s=1)=>x.map((a,k)=>(a-y[k])/s);
const scaled=(x,s)=>x.map(a=>a/s);
const blend=(a,b,w)=>a.map((x,k)=>x+w*(b[k]-x));
const even=x=>x%1===.5?2*Math.round(x/2):Math.round(x);
const clip=(x,a,b)=>Math.max(a,Math.min(b,x));

/** The latest received prefix defines 17 historical control times. Temporal
 * messages may travel in either direction inside that observed prefix. A
 * cardinal cubic through the predicted controls re-registers its echoes.
 * The historical path is used only for the current wall. O(K V H² + T V)
 * per map request (K=17). No future packet or unknown initial pose enters.
 */
export class CurveMapPose {
 constructor(w){this.w=w;this.frames=[];}
 observe(wire,specialist,h,online,weight){
  if(!this.frames.length){
   this.anchor=wire.slamAnchorStart.slice();const a=measuredShape(specialist,wire.slamDirectRanges);
   this.shape=a.map(p=>diff(p,a[0]));
  }
  this.frames.push({p:specialist.map(q=>diff(q,this.anchor)),h,online,weight});
 }
 estimate(){
  const f=this.frames,v=f.length-1,K=17,first=f[0],end=f[v],w=this.w;
  if(v<K-1||end.weight<.5)return null;
  const idx=Array.from({length:K},(_,i)=>even(i*v/(K-1))),bits=idx.map(j=>f[j]);
  let z=bits.map(({p,h},k)=>{
   const center=mean(p),j=idx[k],fr=k/(K-1),prev=f[Math.max(0,j-4)].p;
   return p.map((pt,i)=>linear(w,'enc.2',linear(w,'enc.0',[
    ...h[i],...first.h[i],...scaled(pt,48),...diff(pt,center,12),...scaled(this.shape[i],18),...scaled(first.p[i],20),
    ...diff(pt,prev[i],4),...diff(end.p[i],pt,60),fr,v/100,(1-fr)*v/100],swish)));
  });
  z=z.map(rows=>{const avg=mean(rows);return rows.map(row=>linear(w,'graph.2',linear(w,'graph.0',[...row,...avg,...rows[0]],swish)).map((x,k)=>x+row[k]));});
  for(const [layer,lag] of [1,2,4,8].entries()){
   z=z.map((rows,k)=>rows.map((row,i)=>{
    const input=[...row,...[-2,-1,1,2].flatMap(offset=>z[clip(k+lag*offset,0,K-1)][i])];
    return linear(w,'time.'+layer,input,Math.tanh).map((x,j)=>row[j]+.5*x);
   }));
  }
  const timeMean=first.p.map((_,i)=>mean(z.map(rows=>rows[i])));
  const nodes=z.map((rows,k)=>{
   const avg=mean(rows);
   return rows.map((r,i)=>{
    if(!k&&!i)return [0,0];
    const delta=linear(w,'out.2',linear(w,'out.0',[...r,...timeMean[i],...avg,...z[K-1][i]],swish),Math.tanh);
    return bits[k].p[i].map((x,l)=>x+delta[l]*[48,20][l]);
   });
  });
  return f.map((frame,u)=>{
   let j=0;while(j<K-2&&idx[j+1]<=u)j++;
   const t=(u-idx[j])/Math.max(1,idx[j+1]-idx[j]);
   return frame.online.map((q,i)=>{
    const [a,b,c,d]=[-1,0,1,2].map(off=>nodes[clip(j+off,0,K-1)][i]);
    const world=b.map((x,l)=>this.anchor[l]+x+.5*t*((c[l]-a[l])+t*((2*a[l]-5*x+4*c[l]-d[l])+t*(3*x-a[l]-3*c[l]+d[l]))));
    return blend(q,world,end.weight);
   });
  });
 }
}
