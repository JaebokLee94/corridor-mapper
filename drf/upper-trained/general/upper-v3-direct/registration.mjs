// Temporal two-hypothesis metric registration from measured ranges and learned
// population motion. Every inference reads only measurements through the current time.
const avg=x=>x.reduce((a,b)=>a+b,0)/x.length;
const centre=q=>{const x=avg(q.map(p=>p[0])),y=avg(q.map(p=>p[1]));return q.map(p=>[p[0]-x,p[1]-y]);};
const selected=[3,9,10,11,12,13,14];
function orient(src,target,mirror){
 let dot=0,cross=0;for(let i=0;i<src.length;i++){const x=src[i][0],y=src[i][1]*mirror;dot+=x*target[i][0]+y*target[i][1];cross+=x*target[i][1]-y*target[i][0];}
 const len=Math.hypot(dot,cross)||1,c=dot/len,s=cross/len;return src.map(([x,y])=>[c*x-s*mirror*y,s*x+c*mirror*y]);
}
export class Registration{
 constructor(prior,anchor){this.prior=prior;this.anchor=anchor;this.t=0;this.beams=[];}
 step(q,shape,feat){
  const t=this.t++,knots=this.prior.knots,k=Math.min(knots.length-2,Math.floor(t/5)),a=knots[k],b=knots[k+1],fraction=Math.min(1,(t-a[0])/(b[0]-a[0])),at=i=>a[i]*(1-fraction)+b[i]*fraction;
  const amplitude=Math.max(.7,at(1)),travel=at(2),noise=at(3),node=centre(q),src=centre(shape),n=q.length;
  const g=feat[0].map((_,j)=>avg(feat.map(v=>v[j])));this.first??=g;
  const f=[...selected.map(j=>g[j]-this.first[j]),...selected.map(j=>g[32+j]-this.first[32+j]),...selected.map(j=>(g[j]-this.first[j])*this.first[j])];
  const dy=f.reduce((s,v,j)=>s+v*this.prior.y[j],0),relativeY=node.map((v,i)=>.8*v[1]+.2*10*(feat[i][2]-g[2]));
  const fresh=this.beams.length===0;if(fresh)this.beams=[{sign:1,cost:0},{sign:-1,cost:0}];
  for(const state of this.beams){
   const target=node.map((p,i)=>[
    state.prev ? .8*state.prev[i][0]*amplitude/state.lastAmp+.2*p[0] : state.sign*p[0],
    state.prev ? .7*state.prev[i][1]+.3*relativeY[i] : relativeY[i]]);
   let best=Infinity,chosen;
   for(const mirror of [1,-1]){const z=orient(src,target,mirror);
    const s=z.reduce((v,p,i)=>v+(p[0]-target[i][0])**2+(p[1]-target[i][1])**2,0);
    if(s<best){best=s;chosen=z;}
   }
   const rel=chosen.map(p=>[p[0]-chosen[0][0],p[1]-chosen[0][1]]),x0=rel.map(p=>this.anchor[0]+p[0]/amplitude);
   state.latent??=x0.slice();const gain=t<6?.3:.035;state.latent=state.latent.map((v,i)=>v+gain*(x0[i]-v));
   let evidence=0;for(let i=0;i<n;i++){const u=state.latent[i],p=chosen[i];
    evidence+=Math.max(0,-u,u-7)**2*2.5+.10*(u-3.5)**2+.10*Math.min(22,(p[0]-node[i][0])**2)+.12*(p[1]-relativeY[i])**2;
   }evidence/=n;state.cost=fresh?evidence:.93*state.cost+.07*evidence;
   const anchorX=this.anchor[0]*amplitude+travel,drift=Math.max(-2*noise,Math.min(2*noise,q[0][0]-anchorX));
   const meanRelY=-chosen[0][1];state.baseY??=this.anchor[1]+meanRelY;
   if(t>0&&t<6)state.baseY+=(this.anchor[1]+meanRelY-dy-state.baseY)/(t+1);
   state.output=rel.map((r,i)=>[anchorX+.18*drift+r[0],state.baseY+dy+chosen[i][1]]);
   state.prev=chosen;state.lastAmp=amplitude;
  }
  const e=this.beams[0],v=this.beams[1],w=1/(1+Math.exp(Math.max(-20,Math.min(20,(e.cost-v.cost)/1.5))));
  const est=q.map((p,i)=>[w*e.output[i][0]+(1-w)*v.output[i][0],w*e.output[i][1]+(1-w)*v.output[i][1]]);
  if(!t)est[0]=this.anchor.slice();
  for(let i=0;i<n;i++)if(this.last)est[i][0]=Math.max(this.last[i][0]+.015,est[i][0]);
  this.last=est;
  // Summarize measured optical consistency with the branch's own past map.
  // Use upper-ellipse heights and previous observations from different pairs.
  for(const state of this.beams){
   state.hist??=new Map();let err=0,matches=0;
   for(let i=0;i<n;i++){const pose=state.output[i],h=feat[i][3]*20;if(h<.1)continue;
    const val=pose[1]+h,k=Math.round(pose[0]/2);
    for(let vv=k-1;vv<=k+1;vv++){const old=state.hist.get(vv);if(old)for(let j=0;j<n;j++)if(j!==i&&old[j]){err+=Math.min(6,Math.abs(val-old[j][0]/old[j][1]));matches++;}}
   }
   state.now=matches?err/matches:0;state.smooth=state.smooth==null?state.now:.9*state.smooth+.1*state.now;
   for(let i=0;i<n;i++){const pose=state.output[i],h=feat[i][3]*20;if(h<.1)continue;const k=Math.round(pose[0]/2),v=pose[1]+h;let hist=state.hist.get(k);if(!hist){hist=Array(n);state.hist.set(k,hist);}if(!hist[i])hist[i]=[0,0];hist[i][0]+=v;hist[i][1]++;}
  }
  const metric=[e.cost/5,v.cost/5,e.now/4,v.now/4,e.smooth/4,v.smooth/4,w,dy/6,amplitude/3,noise/3];
  this.predictors=est.map((p,i)=>[...feat[i],...metric,
    (p[0]-this.anchor[0]-.94*t)/10,(p[1]-this.anchor[1])/10,
    (q[i][0]-p[0])/7,(q[i][1]-p[1])/7,
    ...[e,v].flatMap(s=>[(s.output[i][0]-p[0])/8,(s.output[i][1]-p[1])/8,s.latent[i]/5]),
    (e.output[i][0]-v.output[i][0])/10,(e.output[i][1]-v.output[i][1])/10
  ].map(z=>Math.max(-8,Math.min(8,z))));
  return est;
 }
}
