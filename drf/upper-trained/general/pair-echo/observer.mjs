// Per-pair temporal features persist across ticks before any vehicle-wise pooling.
const sigmoid=x=>1/(1+Math.exp(-x)),silu=x=>x*sigmoid(x);
function mat(w,name,x,suffix='') {
  const b=w[name+'.bias'+suffix].data,m=w[name+'.weight'+suffix].data;
  return Array.from(b,(val,i)=>{for(let j=0;j<x.length;j++)val+=x[j]*m[i*x.length+j];return val;});
}
function recurrent(w,name,x,h) {
  const a=mat(w,name,x,'_ih_l0'),b=mat(w,name,h,'_hh_l0'),d=h.length;
  return h.map((v,j)=>{const z=sigmoid(a[d+j]+b[d+j]);return z*v+(1-z)*Math.tanh(a[2*d+j]+sigmoid(a[j]+b[j])*b[2*d+j]);});
}
const mean=rows=>rows[0].map((_,k)=>rows.reduce((s,v)=>s+v[k],0)/rows.length);
const max=rows=>rows[0].map((_,k)=>Math.max(...rows.map(v=>v[k])));

export class TemporalPairObserver {
  constructor(weights,kind,starts){
    this.w=weights;this.kind=kind;this.starts=starts;this.center=mean(starts);this.t=0;
    const n=starts.length,e=n*(n-1)/2;
    this.edgeH=Array.from({length:e},()=>Array(20).fill(0));
    this.temporal=Array.from({length:e},()=>[]);
    this.h=starts.map(()=>Array(40).fill(0));this.cum=starts.map(()=>0);this.last=starts.map(p=>p[0]);
  }
  step({edge,geom}){
    const w=this.w,t=this.t++,u=t/99,bell=Math.max(0,Math.sin(Math.PI*u));
    const n=this.starts.length, messages=this.starts.map(()=>[]);
    this.first??=edge.map(e=>[e[0],e[4]]);
    let k=0;
    for(let i=0;i<n;i++)for(let j=i+1;j<n;j++,k++){
      const e=edge[k],[r,ok]=this.first[k],both=e[4]*ok;
      const v=mat(w,'embedding',[...e,r,ok,(e[0]-r)*both,both]).map(silu);
      let h;
      if(this.kind==='lagbank'){
        const buf=this.temporal[k];buf.push(v);if(buf.length>37)buf.shift();
        h=mat(w,'window',[0,2,5,10,20,36].flatMap(d=>buf[Math.max(0,buf.length-1-d)])).map(silu);
      }else h=this.edgeH[k]=recurrent(w,'edge_rnn',v,this.edgeH[k]);
      for(const [a,sg] of [[i,1],[j,-1]])messages[a].push(mat(w,'message',[...h,...v,sg*e[5],sg*e[6],sg]).map(silu));
    }
    const nodes=messages.map((rows,i)=>{const [x,y]=this.starts[i];return mat(w,'node',[...mean(rows),...max(rows),...geom,u,bell,Math.cos(Math.PI*u),u*u,n/10,x/10,y/20,(x-this.center[0])/8,(y-this.center[1])/12]).map(silu);});
    const fleet=mean(nodes);this.h=nodes.map((v,i)=>recurrent(w,'node_rnn',[...v,...fleet],this.h[i]));
    const common=mean(this.h);
    this.last=this.h.map((h,i)=>{
      const v=mat(w,'out2',mat(w,'out1',[...h,...common,...nodes[i]]).map(silu));
      if(t>0)this.cum[i]+=.03+Math.log1p(Math.exp(Math.min(v[0],40)));
      let clock=92*u+6*u*Math.tanh(v[2])+32*bell*Math.tanh(v[1]);
      if(this.kind==='basis'||this.kind==='basisaux'){
        const knots=v.slice(4).map(q=>.15+Math.log1p(Math.exp(Math.min(q,40)))),sum=[0];
        for(let j=0;j<7;j++)sum.push(sum[j]+(knots[j]+knots[j+1])/14);
        const j=Math.min(6,Math.max(0,Math.floor(7*u))),v0=7*u-j;
        const f=(sum[j]+v0*(knots[j]+.5*v0*(knots[j+1]-knots[j]))/7)/sum[7];
        clock=(92+6*Math.tanh(v[2]))*f;
      }
      const mix=(this.kind==='progress'?.88:.54)*bell*sigmoid(v[3]);
      return Math.max(this.last[i],this.starts[i][0]+(1-mix)*clock+mix*this.cum[i]);
    });
    return this.last;
  }
}
