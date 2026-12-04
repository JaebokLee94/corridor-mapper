import {linear,mean,swish} from './causal-refinement.mjs';

// Seven damped filters encode phase and amplitude of the measured changes. All
// filters start at zero. A constant observation and pose cause zero excitation.
// Input is one measured packet, its causal world pose estimate [V,2], and the
// graph's hidden features [V,H]. Output is a corrected world pose [V,2].
const bank=[9,13,18,25,34,46,62].map(period=>{
  const alpha=Math.exp(-1/(.8*period)),angle=2*Math.PI/period;
  return [alpha*Math.cos(angle),alpha*Math.sin(angle),1-alpha];
});
const scales=[4,36,36,36,36];
export class HarmonicMotion {
  constructor(weights){this.w=weights;this.priorRelative=[];}
  step(wire,poses,hidden){
    const n=poses.length,centre=mean(poses);
    const nodes=poses.map(()=>Array(5).fill(0));
    for(const {i,j,paths} of wire.configs){
      const d=paths.map(p=>p.dHat).filter(x=>x>0&&Number.isFinite(x)).sort((a,b)=>a-b);
      const f=[d.length,d[0]??0,d[1]??d[0]??0,d[Math.floor((d.length-1)/2)]??0,d.at(-1)??0];
      f.forEach((v,k)=>{const a=v/(scales[k]*(n-1));nodes[i-1][k]+=a;nodes[j-1][k]+=a;});
    }
    const first=!this.lastPos,relative=poses.map(p=>p.map((v,k)=>v-centre[k]));
    const priorPos=this.lastPos??poses,priorNodes=this.lastNodes??nodes;
    const priorRelative=this.priorRelative[0]??relative;
    const velocity=poses.map((p,i)=>p.map((v,k)=>v-priorPos[i][k])),common=mean(velocity);
    if(first){
      const zeros=()=>poses.map(()=>bank.map(()=>Array(11).fill(0)));
      this.real=zeros();this.imag=zeros();
    }
    const features=poses.map((p,i)=>{
      const input=[...velocity[i],...velocity[i].map((v,k)=>v-common[k]),
        ...relative[i].map((v,k)=>(v-priorRelative[i][k])/2),
        ...nodes[i].map((v,k)=>6*(v-priorNodes[i][k]))].map(v=>Math.min(4,Math.max(-4,v)));
      for(const [j,[c,s,inject]] of bank.entries()){
        for(const [k,x] of input.entries()){
          const r=this.real[i][j][k],q=this.imag[i][j][k];
          this.real[i][j][k]=c*r-s*q+inject*x;
          this.imag[i][j][k]=s*r+c*q;
        }
      }
      return [...hidden[i],...nodes[i],...velocity[i],relative[i][0]/16,relative[i][1]/8,
        ...this.real[i].flat().map(v=>4*v),...this.imag[i].flat().map(v=>4*v)];
    });
    this.lastPos=poses;this.lastNodes=nodes;this.priorRelative.push(relative);
    if(this.priorRelative.length>2)this.priorRelative.shift();
    if(first)return poses;
    const enc=features.map(x=>linear(this.w,'enc.2',linear(this.w,'enc.0',x,swish),swish));
    const fleet=mean(enc);
    return enc.map((x,i)=>{
      const d=linear(this.w,'read.2',linear(this.w,'read.0',[...x,...fleet],swish),Math.tanh);
      return [poses[i][0]+5*d[0],poses[i][1]+7*d[1]];
    });
  }
}
