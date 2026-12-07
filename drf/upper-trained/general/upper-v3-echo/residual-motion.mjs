// Survey-anchored linear correction in the vertical direction. The same fitted
// coefficient vector is used for both fleet sizes. Current and lagged wall-relative
// heights use only reflected lengths and the causal graph's estimated coordinates.
const quant=(a,p)=>a.length?a[Math.round((a.length-1)*p)]:0;
export class EchoHeightFeatures{
 constructor(){this.history=[];this.t=0;}
 step(poses,edges){
  const n=poses.length;
  if(!this.initial)this.initial=poses.map(p=>p.slice());
  const offset=poses.map((p,i)=>p[1]-this.initial[i][1]),common=offset.reduce((a,b)=>a+b,0)/n;
  const local=poses.map(()=>[]),all=[];
  for(let i=0;i<n;i++)for(let j=i+1;j<n;j++){
   const e=edges[i][j],dx=poses[i][0]-poses[j][0];if(!e[4]||e[0]<=Math.abs(dx))continue;
   const height=.5*(this.initial[i][1]+this.initial[j][1]+Math.sqrt(e[0]**2-dx*dx));
   all.push(height);local[i].push(height);local[j].push(height);
  }
  const summarize=a=>{a.sort((v,w)=>v-w);return [quant(a,.15),quant(a,.50),quant(a,.85),Math.log1p(a.length)];};
  const curr=[summarize(all),...local.map(summarize)];this.history.push(curr);this.first??=curr;
  if(this.history.length>25)this.history.shift();
  const feat=poses.map((p,i)=>{
   let v=[1,this.t/99,offset[i]/5,common/5,(offset[i]-common)/5,this.initial[i][1]/20,(n-3)/7];
   for(const old of [this.first,this.history[Math.max(0,this.history.length-5)],this.history[Math.max(0,this.history.length-16)],this.history[Math.max(0,this.history.length-25)]]){
    for(const slot of [0,i+1]){
     const a=curr[slot],b=old[slot],valid=a[3]>0&&b[3]>0;
     v.push(+(valid),...a.slice(0,3).map((z,k)=>valid?(z-b[k])/5:0));
    }
   }
   v.push(...curr[0].slice(0,3).map(z=>z/30),...curr[i+1].slice(0,3).map(z=>z/30));
   return v.map(z=>Math.max(-8,Math.min(8,z)));
  });
  this.initialFeatures??=feat;
  this.t++;return feat.map((v,i)=>v.map((a,j)=>a-this.initialFeatures[i][j]));
 }
}
