// Inputs are the initial relative formation (metres), elapsed frame and the
// shortest measured echo per pair. Output is cumulative common x travel (m).
// A recurrent residual can change the prediction even at frame 100. No endpoint
// or instantaneous speed is observed. O(9 V²) spatial samples and 13 past frames.
import {RangeFlow} from './range-flow.mjs';
import w from './motion-weights.mjs';

const linear=(z,weight,bias)=>weight.map((row,i)=>row.reduce((s,v,j)=>s+v*z[j],bias[i]));
const sigmoid=x=>1/(1+Math.exp(-x));

export class StraightRangeTravel {
 constructor(starts){
  this.flow=new RangeFlow(starts);
  this.hidden=Array(w.out[0].length).fill(0);
  this.t=0;
 }
 step(edges){
  const ranges=[];
  for(let i=0;i<edges.length;i++)for(let j=i+1;j<edges.length;j++)ranges.push(edges[i][j][4]?edges[i][j][0]:0);
  const t=this.t++,z=this.flow.step(ranges,t).map((v,i)=>(v-w.mean[i])/w.scale[i]);
  const enc=linear(z,w.enc,w.encBias).map(Math.tanh);
  const a=linear(enc,w.ih,w.ib),b=linear(this.hidden,w.hh,w.hb),n=this.hidden.length;
  this.hidden=this.hidden.map((old,j)=>{
   const r=sigmoid(a[j]+b[j]),gate=sigmoid(a[j+n]+b[j+n]);
   return gate*old+(1-gate)*Math.tanh(a[j+2*n]+r*b[j+2*n]);
  });
  const u=t/99;
  return w.meanTravel*u+12*Math.min(8*u,1)*Math.tanh(linear(this.hidden,w.out,w.outBias)[0]);
 }
}
