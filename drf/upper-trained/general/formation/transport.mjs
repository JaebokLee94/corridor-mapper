const D=52;
const H=20,W=101,round=Math.fround;

// Spatial softmax over the baseline, physical refit and transported map. Input is the
// current 101 x 52 feature matrix. Return the blended vertical correction
// in metres on the 1m grid. No trajectory class or coordinate-source input.
// O(W (D H + 12 H²)) time, O(W H + D) reusable float32 activation memory.
export function createTransport({mean,std,weights}){
  function layer(key){
    return {w:new Float32Array(weights[key+'.weight'].flat()),b:weights[key+'.bias']};
  }
  const first=layer('first'),blocks=[0,1,2,3].map(i=>layer('blocks.'+i)),head=layer('head');
  const z=new Float32Array(D);
  let h=new Float32Array((W+16)*H),next=new Float32Array(h.length);
  return (oldHeights,updated)=>{
    const columns=updated.map((v,i)=>{
      // Columns 1,2,47 are the baseline height, refit support and refit height.
      const old=oldHeights[i],valid=Number.isFinite(old)?v[2]:0;
      const change=valid?round(round(v[47])-round(old)):0;
      const diff=v[0]&&Number.isFinite(old)?Math.max(-8,Math.min(8,old-v[1])):0;
      return [...v,valid,change,Math.abs(change),diff];
    });
    for(let x=0;x<W;x++){
      const v=columns[x];
      for(let j=0;j<D;j++){
        const u=round(round(round(v[j])-mean[j])/std[j]);
        z[j]=Math.max(-5,Math.min(5,u))*v[0];
      }
      for(let i=0;i<H;i++){
        let a=first.b[i];
        for(let j=0;j<D;j++)a+=first.w[D*i+j]*z[j];
        h[(x+8)*H+i]=Math.max(0,a);
      }
    }
    let stride=H;
    for(const {w,b} of blocks){
      for(let x=0;x<W;x++){
        const centre=(x+8)*H;
        for(let i=0;i<H;i++){
          let a=b[i],k=i*H*3;
          for(let t=centre-stride;t<=centre+stride;t+=stride){
            for(let j=0;j<H;j++)a+=w[k++]*h[t+j];
          }
          next[centre+i]=h[centre+i]+.5*Math.max(0,round(a));
        }
      }
      [h,next]=[next,h];
      stride*=2;
    }
    const dy=new Float32Array(W);
    for(let x=0;x<W;x++){
      const row=columns[x], score=head.b.slice();
      for(let k=0;k<3;k++){
        for(let j=0;j<H;j++)score[k]+=head.w[k*H+j]*h[(x+8)*H+j];
      }
      if(!row[2])score[1]=-Infinity;
      if(!row[48])score[2]=-Infinity;
      const max=Math.max(...score);
      const [a,b,c]=score.map(v=>Math.exp(v-max));
      dy[x]=(b*round(round(row[47])-round(row[1]))+c*row[49])/(a+b+c);
    }
    return dy;
  };
}

export function applyFusion(lines,dy){
  return lines.map(line=>line.map(([x,y])=>{
    if(x<0||x>100)return [x,y];
    const k=Math.min(99,Math.floor(x));
    return [x,y+dy[k]+(x-k)*(dy[k+1]-dy[k])];
  }));
}
