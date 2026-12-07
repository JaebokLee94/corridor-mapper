// Causal temporal convolutions over the survey-anchored echo summaries. Left padding
// repeats the first available state, so the first report remains exactly the survey.
// O(V*32²) work and O(V*32*40) history, independent of elapsed drive length.
import {PairHeightDifferences} from './cross-features.mjs';
import {EchoHeightFeatures} from '../upper-v3-echo/residual-motion.mjs';
const affine=(x,layer)=>layer.w.map((row,i)=>row.reduce((sum,w,j)=>sum+w*x[j],layer.b[i]));
const relu=x=>x.map(v=>Math.max(0,v)),mean=rows=>rows[0].map((_,j)=>rows.reduce((s,v)=>s+v[j],0)/rows.length);
export class TemporalResidual{
 constructor(weights,route){this.cross=new PairHeightDifferences();this.weights=weights;this.route=route;this.features=new EchoHeightFeatures();this.t=0;this.buffers=[[],[],[],[]];}
 step(p,edges){
  this.start??=p.map(x=>x.slice());
  const f=this.features.step(p,edges),time=this.t/99,kind=['upper','random','straight'].map(k=>+(this.weights.conditioned&&this.route===k));
  const cross=this.cross.step(p,edges);
  const v=p.map(([x,y],i)=>{
   const [sx,sy]=this.start[i];
   return relu(affine([...f[i],sx/7,sy/25,(x-sx-93*time)/6,(y-sy)/6,time,...kind,...cross[i]],this.weights.inp));
  });
  const group=mean(v);let state=v.map(z=>relu(affine([...z,...group],this.weights.mix)));
  for(const [l,d] of [1,3,8,20].entries()){
   const buf=this.buffers[l];buf.push(state);if(buf.length>1+2*d)buf.shift();
   const taps=[buf[Math.max(0,buf.length-1-2*d)],buf[Math.max(0,buf.length-1-d)],buf.at(-1)],layer=this.weights.tem[l];
   state=state.map((row,i)=>row.map((v,j)=>{
    let a=layer.b[j];for(let k=0;k<row.length;k++)for(let h=0;h<3;h++)a+=layer.w[j][k][h]*taps[h][i][k];
    return v+.5*Math.max(0,a);
   }));
  }
  const shared=mean(state),correction=state.map(row=>affine([...row,...shared],this.weights.out).map(x=>8*Math.tanh(x)));
  this.initial??=correction;
  const raw=p.map((pt,i)=>pt.map((v,j)=>v+correction[i][j]-this.initial[i][j]));
  const q=raw.map(([x,y],i)=>[this.t?this.last[i][0]+Math.max(.02,x-this.lastRaw[i][0]):p[i][0],this.t?y:p[i][1]]);
  this.lastRaw=raw;this.last=q;this.t++;return q;
 }
}
