import {formation,compose} from './state.mjs';
import {scan} from './scan.mjs';

const H=32;
const sigmoid=x=>1/(1+Math.exp(-x));
function linear(matrix,bias,x){
  return matrix.map((row,k)=>{
    let v=bias[k];
    for(let j=0;j<x.length;j++)v+=row[j]*x[j];
    return v;
  });
}

// One receiver per trajectory. Current poses [N,2] and i<j ranges in m,
// optionally a strictly prior map, -> corrected [N,2] world coordinates.
// Each car owns its H recurrent entries. Cost O(N H (D+H)) per frame
// plus feature extraction / optional scan. State O(N H) plus formation.
export function createFormationFilter(model,config={}){
  const {weights:w,mean,std}=model,D=model.scan?83:71;
  if(mean.length!==D || std.length!==D || !std.every(v=>v>0))
    throw RangeError('Invalid formation normalization');
  const features=formation();
  let hidden,previous;
  return function step(p,echoes,rangesOrNull,priorLines){
    const first=!hidden,n=p.length;
    if(first)hidden=Array.from({length:n},()=>new Float32Array(H));
    if(n!==hidden.length)throw RangeError('Vehicle count changed during trajectory');
    const state=features(p,echoes,rangesOrNull);
    const extra=model.scan?scan(p,echoes,priorLines):null;
    const pool=new Float64Array(H);
    const local=state.rows.map((row,i)=>{
      if(extra)row.push(...extra);
      if(row.length!==D)throw RangeError('Unexpected formation feature width');
      // Training packets are stored as float32, before standardization.
      const x=row.map((v,j)=>Math.fround(Math.max(-6,Math.min(6,(Math.fround(v)-mean[j])/std[j]))));
      const h=hidden[i];
      const a=linear(w['gru.weight_ih_l0'],w['gru.bias_ih_l0'],x);
      const b=linear(w['gru.weight_hh_l0'],w['gru.bias_hh_l0'],h);
      // PyTorch gate order r,z,n. Reset scales the hidden affine bias too.
      for(let k=0;k<H;k++){
        const r=sigmoid(a[k]+b[k]),z=sigmoid(a[H+k]+b[H+k]);
        const candidate=Math.tanh(a[2*H+k]+r*b[2*H+k]);
        h[k]=(1-z)*candidate+z*h[k];
        pool[k]+=h[k]/n;
      }
      return linear(w['local.weight'],w['local.bias'],h);
    });
    if(first){previous=p;return p;}
    const global=linear(w['global_head.weight'],w['global_head.bias'],pool);
    const q=compose(state,global,local,config);
    // Euclidean projection onto the simulator's forward-only half-space.
    if(config.forward)for(let i=0;i<n;i++)q[i][0]=Math.max(q[i][0],previous[i][0]+1e-6);
    previous=q;
    return q;
  };
}
