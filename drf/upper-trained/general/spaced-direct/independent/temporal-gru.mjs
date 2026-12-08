// Per-frame graph pooling + a per-vehicle GRU, using the same measured features as training.
import {DirectFeatures} from './observer.mjs';

function affine(x,w,b){
 return w.map((row,i)=>{
  let sum=b[i];for(let j=0;j<x.length;j++)sum+=x[j]*row[j];return sum;
 });
}
const sigmoid=x=>1/(1+Math.exp(-x));
const silu=x=>x*sigmoid(x);

export class DirectGRU {
 constructor(n,weights,alpha){
  this.n=n;this.weights=weights;this.alpha=alpha;this.features=new DirectFeatures(n);
  this.hidden=Array.from({length:n},()=>new Float64Array(48));
 }
 step(wire,prior){
  if(prior.some(p=>!p)||wire.slamDirectRanges?.length!==this.n*(this.n-1)/2)this.disabled=true;
  if(this.disabled)return null;
  const W=this.weights.layers;
  this.current=this.features.step(wire,prior);
  const h=this.current.map(row=>affine(row.map((a,i)=>Math.max(-12,Math.min(12,(a-this.weights.mean[i])*this.weights.inv[i]))),W['features.weight'],W['features.bias']).map(silu));
  const global=[...h[0].map((_,k)=>h.reduce((s,q)=>s+q[k],0)/h.length),
                ...h[0].map((_,k)=>Math.max(...h.map(q=>q[k])))];
  const out=h.map((a,i)=>{
   const old=this.hidden[i],l=affine([...a,...global],W['cell.weight_ih_l0'],W['cell.bias_ih_l0']),
         r=affine(old,W['cell.weight_hh_l0'],W['cell.bias_hh_l0']);
   this.hidden[i]=old.map((v,k)=>{
    const reset=sigmoid(l[k]+r[k]),update=sigmoid(l[k+48]+r[k+48]);
    return update*v+(1-update)*Math.tanh(l[k+96]+reset*r[k+96]);
   });
   const mid=affine(this.hidden[i],W['out.0.weight'],W['out.0.bias']).map(silu);
   const delta=affine(mid,W['out.2.weight'],W['out.2.bias']).map(v=>this.alpha*16*Math.tanh(v/2));
   return [Math.max(this.previous?this.previous[i][0]+.015:-Infinity,prior[i][0]+delta[0]),prior[i][1]+delta[1]];
  });
  if(wire.t===1)out[0]=wire.slamAnchorStart.slice();
  this.previous=out;return out;
 }
}
