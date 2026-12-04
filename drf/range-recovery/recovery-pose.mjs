// Causal three-scale temporal convolutions operate on attention-pooled unordered
// pair sets. In Direct mode exactly one world anchor is accepted. No labels,
// route index or frame-to-motion lookup enters this implementation.
const clamp=x=>Math.max(-8,Math.min(8,x));
const affine=(w,l,x,activation)=>w[l+'.weight'].map((row,i)=>{
  let y=w[l+'.bias'][i];for(let k=0;k<x.length;k++)y+=row[k]*x[k];
  return activation?activation(y):y;
});
const softmax=xs=>{const top=Math.max(...xs),q=xs.map(x=>Math.exp(x-top)),s=q.reduce((a,b)=>a+b,0);return q.map(x=>x/s);};
const mean=rows=>rows[0].map((_,k)=>rows.reduce((sum,r)=>sum+r[k],0)/rows.length);
export class RecoveryPose{
  constructor(survey,{direct=false,weights,conditional=false}={}){
    this.direct=direct;this.weights=weights;this.conditional=conditional;
    if(direct){
      if(!Number.isInteger(survey.vehicles)||!Array.isArray(survey.anchor)||survey.anchor.length!==2)throw Error('Direct needs one anchor and the fleet size');
      this.n=survey.vehicles;this.start=Array.from({length:this.n},()=>survey.anchor.slice());
    }else{this.start=survey.map(p=>p.slice());this.n=survey.length;}
    this.local=this.start.map(p=>p.map((v,k)=>v-mean(this.start)[k]));
    this.raw=[];this.history=[[],[],[]];this.position=this.start.map(p=>p.slice());
    this.integrated=this.start.map(()=>[0,0]);
  }
  step(links,ranges=[]){
    const n=this.n,w=this.weights,empty=()=>[0,0,0,0,0,0],raw=Array.from({length:n},()=>Array.from({length:n},empty));
    for(const {i,j,paths} of links){
      const z=paths.map(p=>p.dHat).filter(v=>v>0&&Number.isFinite(v)).sort((a,b)=>a-b);
      raw[i][j]=raw[j][i]=[z.length,z[0]??0,z[1]??z[0]??0,z[Math.floor((z.length-1)/2)]??0,z.at(-1)??0,0];
    }
    if(this.direct)for(const {i,j,dHat} of ranges){raw[i-1][j-1][5]=dHat;raw[j-1][i-1][5]=dHat;}
    const first=!this.origin;
    if(first)this.origin=raw;
    const prior=l=>l===0?this.origin:this.raw[Math.max(0,this.raw.length-l)]??raw;
    const past=[4,16,0].map(prior);
    const nodes=[],active=Array(n).fill(false);
    for(let i=0;i<n;i++){
      const embeds=[],logits=[];
      for(let j=0;j<n;j++)if(i!==j){
        const x=raw[i][j],f=[x[0]/5,...x.slice(1,5).map(v=>v/45),this.direct?x[5]/25:0];
        if(x[0]>0||(this.direct&&x[5]>0))active[i]=true;
        for(const z of past){
          const y=z[i][j];for(let k=1;k<=4;k++)f.push(x[0]&&y[0]?(x[k]-y[k])/8:0);
          f.push(this.direct?(x[5]-y[5])/8:0);
        }
        const a=this.local[i],b=this.local[j];
        f.push((a[0]-b[0])/15,(a[1]-b[1])/8,a[0]/15,a[1]/8,b[0]/15,b[1]/8,
          Number(this.direct&&i===0),Number(this.direct&&j===0));
        const e=affine(w,'edge2',affine(w,'edge1',f.map(clamp),Math.tanh),Math.tanh);
        logits.push(affine(w,'att',e)[0]);embeds.push(e);
      }
      const weights=softmax(logits),weighted=embeds[0].map((_,k)=>embeds.reduce((s,e,j)=>s+weights[j]*e[k],0));
      const maximum=embeds[0].map((_,k)=>Math.max(...embeds.map(e=>e[k])));
      nodes.push(affine(w,'node',[...weighted,...maximum],Math.tanh));
    }
    this.raw.push(raw);if(this.raw.length>16)this.raw.shift();
    const fleet=mean(nodes);let hidden=nodes.map(node=>affine(w,'combine',[...node,...fleet],Math.tanh));
    for(const [layer,lag] of [1,4,16].entries()){
      const ring=this.history[layer],get=k=>ring[Math.max(0,ring.length-k)]??hidden;
      const p=get(lag),q=get(2*lag);
      const next=hidden.map((h,i)=>affine(w,'temporal.'+layer,[...h,...p[i],...q[i]],Math.tanh).map((v,k)=>h[k]+.6*v));
      ring.push(hidden);if(ring.length>2*lag)ring.shift();hidden=next;
    }
    const mixture=affine(w,'fleet',mean(hidden)),pi=softmax(mixture.slice(0,3));
    if(this.conditional){const mode=pi.indexOf(Math.max(...pi));pi.fill(0);pi[mode]=1;}
    const v=[0,1].map(k=>pi.reduce((s,p,j)=>s+p*(Math.tanh(mixture[3+2*j+k])*[.85,.65][k]+(k===0?(j-1)*.85:0)),0));
    const out=hidden.map(h=>affine(w,'read',h,Math.tanh)),avg=mean(out);
    const offset=out.map(h=>[10*h[2],8*h[3]]);
    if(first){
      this.offset0=offset;
      if(this.direct){
        this.start=out.map(h=>[0,1].map(k=>this.start[0][k]+30*(h[4+k]-out[0][4+k])));
        this.position=this.start.map(p=>p.slice());
      }
    }else{
      for(let i=0;i<n;i++)if(active[i]){
        for(let k=0;k<2;k++)this.integrated[i][k]+=v[k]+[.8,.55][k]*(out[i][k]-avg[k]);
        this.position[i]=this.start[i].map((s,k)=>s+this.integrated[i][k]+offset[i][k]-this.offset0[i][k]);
      }
    }
    return this.position.map(p=>p.slice());
  }
}
