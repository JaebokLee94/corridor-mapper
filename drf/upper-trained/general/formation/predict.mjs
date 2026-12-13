// Input: one 101 x 48 spatial profile at an observed prefix. Output:
// signed correction (m) at supported columns. Five dilations in metres,
// O(101*(48*32+15*32^2)) operations, O(101*32) temporary storage.
function network({mean,std,weights}){
  const D=48,H=32,W=101;
  const layer=key=>[Float32Array.from(weights[key+'.weight'].flat()),weights[key+'.bias']];
  const [first,b0]=layer('first'),blocks=[0,1,2,3,4].map(i=>layer('blocks.'+i)),[out,b1]=layer('head');
  let h=new Float32Array((W+32)*H),next=new Float32Array(h.length);
  const z=new Float32Array(D);
  return columns=>{
    for(let x=0;x<W;x++){
      const v=columns[x],row=v;
      for(let j=0;j<D;j++)z[j]=v[0]*Math.min(6,Math.max(-6,(Math.fround(row[j])-mean[j])/std[j]));
      for(let i=0;i<H;i++){
        let val=b0[i];
        for(let j=0;j<D;j++)val+=first[i*D+j]*z[j];
        h[(x+16)*H+i]=Math.max(0,val);
      }
    }
    let d=H;
    for(const [w,b] of blocks){
      for(let x=0;x<W;x++){
        const mid=(x+16)*H;
        for(let i=0;i<H;i++){
          let value=b[i],k=3*i*H;
          for(let j=mid-d;j<=mid+d;j+=d)for(let l=0;l<H;l++)value+=w[k++]*h[j+l];
          next[mid+i]=h[mid+i]+.5*Math.max(0,value);
        }
      }
      [h,next]=[next,h];d*=2;
    }
    return Float64Array.from(columns,(v,x)=>{
      if(!v[0])return 0;
      let a=b1[0];
      for(let i=0;i<H;i++)a+=out[i]*h[(x+16)*H+i];
      return 4*Math.tanh(a/4);
    });
  };
}

// Three fixed training seeds, common to all sensor and mask variants.
export function calibrate(models){
  const nets=models.map(network);
  return columns=>{
    const mean=new Float64Array(columns.length);
    for(const predict of nets){
      const delta=predict(columns);
      for(let i=0;i<mean.length;i++)mean[i]+=delta[i]/nets.length;
    }
    return mean;
  };
}
