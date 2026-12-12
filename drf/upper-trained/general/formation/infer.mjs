import {formation,compose} from './state.mjs';
import {scan} from './scan.mjs?v=direction1';
import {fuseMotion} from './direction.mjs';

const sigmoid=x=>1/(1+Math.exp(-x));
function linear(matrix,bias,x){
  return matrix.map((row,k)=>{
    let v=bias[k];
    for(let j=0;j<x.length;j++)v+=row[j]*x[j];
    return v;
  });
}

// PyTorch GRU gate order r,z,n. Apply reset to the hidden bias too.
function recurrent(w,key,x,h){
  const H=h.length;
  const a=linear(w[key+'.weight_ih_l0'],w[key+'.bias_ih_l0'],x);
  const b=linear(w[key+'.weight_hh_l0'],w[key+'.bias_hh_l0'],h);
  for(let k=0;k<H;k++){
    const r=sigmoid(a[k]+b[k]),z=sigmoid(a[H+k]+b[H+k]);
    const candidate=Math.tanh(a[2*H+k]+r*b[2*H+k]);
    h[k]=(1-z)*candidate+z*h[k];
  }
}
function project(p,previous){
  for(let i=0;i<p.length;i++)p[i][0]=Math.max(p[i][0],previous[i][0]+1e-6);
  return p;
}

// One receiver per trajectory. Current poses [N,2] and i<j ranges in m,
// optionally a strictly prior map, -> corrected [N,2] world coordinates.
// Each car owns its H recurrent entries. Cost O(N H (D+H)) per frame
// plus feature extraction / optional scan. State O(N H) plus formation.
export function createFormationFilter(model,config={}){
  const {weights:w,mean,std}=model,directional=!!w['revisit.weight_ih_l0'];
  const D=directional?90:model.scan?83:71,H=directional?48:32;
  if(mean.length!==D || std.length!==D || !std.every(v=>v>0))
    throw RangeError('Invalid formation normalization');
  const features=formation();
  const history=[];
  let hidden,previous,shift=[0,0];
  function step(p,echoes,rangesOrNull,priorLines){
    const first=!hidden,n=p.length;
    if(first)hidden=Array.from({length:n},()=>new Float32Array(H));
    if(n!==hidden.length)throw RangeError('Vehicle count changed during trajectory');
    const state=features(p,echoes,rangesOrNull);
    const extra=model.scan?scan(p,echoes,priorLines,directional):null;
    const pool=new Float64Array(H),moment=directional?new Float64Array(H):null;
    const local=state.rows.map((row,i)=>{
      if(extra)row.push(...extra);
      if(row.length!==D)throw RangeError('Unexpected formation feature width');
      // Training packets are stored as float32, before standardization.
      const x=row.map((v,j)=>Math.fround(Math.max(-6,Math.min(6,(Math.fround(v)-mean[j])/std[j]))));
      const h=hidden[i];
      recurrent(w,'gru',x,h);
      for(let k=0;k<H;k++){
        pool[k]+=h[k]/n;
        if(moment)moment[k]+=h[k]*h[k]/n;
      }
      return linear(w['local.weight'],w['local.bias'],h);
    });
    const raw=linear(w['global_head.weight'],w['global_head.bias'],pool);
    if(directional){
      shift=first?[0,0,raw[2]]:fuseMotion(raw,shift);
      history.push({f:state.f,local,shift,input:[...pool,...moment,...raw,...shift]});
    }
    if(first){previous=p;return p;}
    const q=compose(state,directional?shift:raw,local,config);
    previous=config.forward?project(q,previous):q;
    return previous;
  }
  // Only recorded observations through now. Reconstruct the map's history
  // from a fresh reverse state without modifying any issued pose or filter
  // state. Each refresh costs O(T(H²+N)) work and O(T(H+N)) storage.
  if(directional)step.mapPoses=()=>{
    const h=new Float32Array(H),poses=new Array(history.length);
    for(let i=history.length-1;i>0;i--){
      const row=history[i];
      recurrent(w,'revisit',row.input,h);
      const change=linear(w['refine.weight'],w['refine.bias'],h);
      poses[i]=compose(row,row.shift.map((x,j)=>x+change[j]),row.local,config);
    }
    poses[0]=history[0].f.p;
    if(config.forward)for(let t=1;t<poses.length;t++)project(poses[t],poses[t-1]);
    return poses;
  };
  return step;
}
