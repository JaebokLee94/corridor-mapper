import {DirectPoseFeatures} from './direct-pose-features.mjs?v=20261204-echo-only-joint';
import weights from './models/direct-pose.mjs?v=20261204-echo-only-joint';

const sigmoid=x=>1/(1+Math.exp(-x));
function affine(name,x){
  return weights[name+'.weight'].map((row,k)=>row.reduce((s,w,i)=>s+w*x[i],weights[name+'.bias'][k]));
}
function gates(name,x){
  return weights['gru.weight_'+name+'_l0'].map((row,k)=>row.reduce((s,w,i)=>s+w*x[i],weights['gru.bias_'+name+'_l0'][k]));
}
// The shared per-vehicle GRU estimates world offsets from V1's initial anchor.
// World orientation is a learned prior. Distances alone leave that gauge open.
// Runtime O(V²P + V H²) and state O(VH), with H=32 and P paths per pair.
export class DirectPosePredictor{
  constructor(n,anchor){
    this.n=n;this.anchor=anchor.slice();this.features=new DirectPoseFeatures(n);
    this.hidden=Array.from({length:n},()=>Array(32).fill(0));
    this.integral=Array.from({length:n},()=>[0,0]);
  }
  step(configs,ranges){
    const local=this.features.step(configs,ranges).map(x=>affine('node',x).map(Math.tanh));
    const global=local[0].map((_,k)=>local.reduce((a,v)=>a+v[k],0)/this.n);
    const first=this.origin===undefined;
    return local.map((x,i)=>{
      const old=this.hidden[i],a=gates('ih',[...x,...global,...local[0]]),b=gates('hh',old);
      const h=old.map((p,k)=>{
        const r=sigmoid(a[k]+b[k]),z=sigmoid(a[32+k]+b[32+k]);
        return (1-z)*Math.tanh(a[64+k]+r*b[64+k])+z*p;
      });
      this.hidden[i]=h;
      const y=affine('out',h),offset=[20*Math.tanh(y[2]),20*Math.tanh(y[3])];
      if(first&&i===0)this.origin=offset.slice();
      if(!first)for(let k=0;k<2;k++)this.integral[i][k]+=1.8*Math.tanh(y[k]);
      return offset.map((v,k)=>this.anchor[k]+this.integral[i][k]+v-this.origin[k]);
    });
  }
}
