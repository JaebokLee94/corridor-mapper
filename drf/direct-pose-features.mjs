// One causal feature vector per vehicle from unordered echo and direct ranges.
// A binary indicator distinguishes the single surveyed vehicle. All other nodes
// use the same functions. Input IDs are one based; ranges are in metres.
const clip=x=>Math.max(-8,Math.min(8,x));
export const directFeatureCount=37;
export class DirectPoseFeatures{
  constructor(n){this.n=n;this.history=Array(n);}
  step(configs,readings){
    const nodes=Array.from({length:this.n},()=>({d:[],a:[],b:[],extra:[],toAnchor:0,heard:0}));
    const direct=new Map();
    for(const {i,j,dHat} of readings){
      const d=Math.max(0,dHat),a=Math.min(i,j)-1,b=Math.max(i,j)-1;
      direct.set(a*this.n+b,d);
      nodes[a].d.push(d);nodes[b].d.push(d);
      if(a===0)nodes[b].toAnchor=d;
    }
    for(const {i,j,paths} of configs){
      const r=paths.map(p=>p.dHat).filter(x=>Number.isFinite(x)&&x>0);
      if(!r.length)continue;
      const a=Math.min(i,j)-1,b=Math.max(i,j)-1,minimum=Math.min(...r),maximum=Math.max(...r);
      const d=direct.get(a*this.n+b);
      for(const node of [nodes[a],nodes[b]]){
        node.heard+=Math.min(10,r.length);
        node.a.push(minimum);node.b.push(maximum);if(d!==undefined)node.extra.push(minimum-d);
      }
    }
    const stat=(xs,kind)=>xs.length?(kind==='min'?Math.min(...xs):kind==='max'?Math.max(...xs):xs.reduce((a,b)=>a+b,0)/xs.length):0;
    return nodes.map((v,i)=>{
      const x=[v.toAnchor/20,stat(v.d)/20,stat(v.d,'max')/30,stat(v.d,'min')/12,
        stat(v.a)/45,stat(v.a,'min')/35,stat(v.b)/55,stat(v.extra)/30,v.heard/(this.n-1)/4];
      const h=this.history[i]??={first:x.slice(),fast:x.slice(),slow:x.slice()};
      const f=[Number(i===0)];
      for(let k=0;k<x.length;k++){
        h.fast[k]+=.45*(x[k]-h.fast[k]);h.slow[k]+=.07*(x[k]-h.slow[k]);
        f.push(h.first[k],2*(h.fast[k]-h.first[k]),6*(h.fast[k]-h.slow[k]),4*(x[k]-h.fast[k]));
      }
      return f.map(clip);
    });
  }
}
