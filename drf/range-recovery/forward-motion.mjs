const clamp=(x,lo,hi)=>Math.max(lo,Math.min(hi,x));
const positiveRange=r=>Number.isFinite(r.dHat)&&r.dHat>0;
// H200 fit on 12 independent wall seeds × four simulator configurations × two fleet sizes.
const calibration={
  echo:[.9318971220217572,-.0003582815842533408,.3425985915499446],
  direct:[.928853979405965,.004057122098540623,.6018455933274187],
};

/** Project a causal sensor-derived proposal into positive world-x increments. The shared
 * speed prior is in m/snapshot. A centered per-car residual retains relative motions;
 * a weak direct-distance stress correction applies at the current frame only. O(V²).
 */
export class ForwardRangeMotion {
  constructor({direct=false,coefficients,exitFrame=Infinity}={}){
    this.direct=direct;this.exitFrame=exitFrame;this.coefficients=coefficients??calibration[direct?'direct':'echo'];
  }
  step(proposal,wire){
    if(!this.previous){
      this.previous=proposal.map(p=>p.slice());this.raw=proposal.map(p=>p.slice());
      return this.previous.map(p=>p.slice());
    }
    const [speed,globalGain,localGain]=this.coefficients;
    // The surveyed course ends near the exit at the published frame. For a
    // longer display, taper the forward prior and its stress correction together.
    const elapsed=Math.max(0,wire.t-this.exitFrame),pace=1/(1+elapsed)**2;
    const prev=this.previous;
    const dx=proposal.map((p,i)=>this.raw[i]?clamp(p[0]-this.raw[i][0],-3,3):0);
    const common=dx.length?dx.reduce((a,b)=>a+b,0)/dx.length:0;
    const next=prev.map(([x,y],i)=>{
      if(!proposal[i])return [x+pace*speed,y];
      const motion=clamp(speed+globalGain*common+localGain*(dx[i]-common),.05,3);
      return [x+pace*motion,proposal[i][1]];
    });
    for(let i=next.length;i<proposal.length;i++)next.push(proposal[i].slice());
    if(this.direct){
      const corrections=next.map(()=>[0,0,0]);
      for(const range of wire.slamDirectRanges??[]){
        const a=range.i-1,b=range.j-1;
        if(!next[a]||!next[b]||!positiveRange(range))continue;
        const x=next[a][0]-next[b][0],y=next[a][1]-next[b][1],d=Math.hypot(x,y);
        if(d<1e-6)continue;
        const scale=.20*clamp((range.dHat-d)/d,-.5,.5);
        corrections[a][0]+=scale*x;corrections[a][1]+=scale*y;corrections[a][2]++;
        corrections[b][0]-=scale*x;corrections[b][1]-=scale*y;corrections[b][2]++;
      }
      for(let i=0;i<next.length;i++){
        const [x,y,n]=corrections[i];if(!n)continue;
        next[i][0]=Math.max((prev[i]?.[0]??-Infinity)+pace*.05,next[i][0]+pace*x/n);next[i][1]+=y/n;
      }
    }
    this.raw=proposal.map(p=>p.slice());this.previous=next;
    return next.map(p=>p.slice());
  }
}
