import {build} from './features.mjs';

const W=101,C=32,H=20,round=Math.fround;
// PyTorch Conv1d stores [out,in,tap]. Its linear view in fit.py uses
// [out,tap,in] for the concatenated left, centre and right feature vectors.
function compile(member){
  const layer=name=>{
    const kernel=member[name+'.weight'],bias=member[name+'.bias'];
    const width=kernel[0][0].length,weight=new Float32Array(kernel.flat(2).length);
    let k=0;
    for(const row of kernel)for(let t=0;t<width;t++)for(const channel of row)weight[k++]=channel[t];
    return {weight,bias};
  };
  return {first:layer('first'),blocks:[0,1,2,3].map(i=>layer('blocks.'+i)),head:layer('head')};
}

// Reusable float32 buffers. Hidden rows have eight zero rows on either
// side for dilation 1,2,4,8. Only the inputs are masked, as during training.
// Per member O(W*(C*H + 12*H²)) work, O(W*(C+H)) scratch across members.
export function createField({mean,std,members}){
  const models=members.map(compile);
  const features=new Float32Array(W*C),dy=new Float32Array(W),confidence=new Float32Array(W);
  let h=new Float32Array((W+16)*H),next=new Float32Array(h.length);
  function forward({first,blocks,head}){
    for(let x=0;x<W;x++)for(let i=0;i<H;i++){
      let sum=first.bias[i];
      for(let j=0;j<C;j++)sum+=first.weight[i*C+j]*features[x*C+j];
      h[(x+8)*H+i]=Math.max(sum,0);
    }
    let stride=H;
    for(const {weight,bias} of blocks){
      for(let x=0;x<W;x++){
        const centre=(x+8)*H;
        for(let i=0;i<H;i++){
          let sum=bias[i],k=3*i*H;
          for(let a=centre-stride;a<=centre+stride;a+=stride){
            for(let j=0;j<H;j++)sum+=weight[k++]*h[a+j];
          }
          next[centre+i]=h[centre+i]+.5*Math.max(0,round(sum));
        }
      }
      [h,next]=[next,h];
      stride*=2;
    }
    for(let x=0;x<W;x++){
      let y=head.bias[0],logit=head.bias[1];
      for(let j=0;j<H;j++){
        const v=h[(x+8)*H+j];
        y+=head.weight[j]*v;
        logit+=head.weight[H+j]*v;
      }
      dy[x]+=round(3*Math.tanh(round(round(y)/3)));
      confidence[x]+=round(1/(1+Math.exp(-round(logit))));
    }
  }
  // Base and physical curves in metres. Rows are observe() outputs for
  // the current prefix only. Leave topology and unsupported x unchanged.
  return (base,phys,rows,n,direct,arm,report)=>{
    const unchanged=report?{curves:base}:base;
    if(!base?.length||!rows?.some(r=>r.edges.length)||!models.length)return unchanged;
    if(rows.some(r=>r.poses.length!==n||r.poses.some(p=>!p)))return unchanged;
    if(!['field-full','field-adaptive','field-bounded'].includes(arm))throw new RangeError('Unknown field arm');
    const columns=build(base,phys??[],rows,n,direct);
    for(let x=0;x<W;x++)for(let j=0;j<C;j++){
      const z=round(round(round(columns[x][j])-mean[j])/std[j]);
      if(!Number.isFinite(z))return unchanged;
      features[x*C+j]=Math.max(-5,Math.min(5,z))*columns[x][0];
    }
    dy.fill(0);confidence.fill(0);
    for(const model of models)forward(model);
    for(let x=0;x<W;x++){
      const y=round(dy[x]/models.length),p=round(confidence[x]/models.length);
      dy[x]=arm==='field-full'?y:arm==='field-bounded'?.4*y:(1-.85*p)*y;
    }
    const apply=lines=>lines.map(line=>line.map(([x,y])=>{
      if(x<0||x>100)return [x,y];
      const i=Math.min(99,Math.floor(x));
      return [x,y+dy[i]+(x-i)*(dy[i+1]-dy[i])];
    }));
    const curves=apply(base);
    if(!report)return curves;
    const result={curves};
    for(const key of ['supportedCurves','interpolatedCurves']){
      if(report[key])result[key]=report[key]===base?curves:apply(report[key]);
    }
    return result;
  };
}
