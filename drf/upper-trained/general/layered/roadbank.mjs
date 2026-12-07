const linear=(row,l)=>l.w.map((w,i)=>w.reduce((s,v,k)=>s+v*row[k],l.b[i]));
function insert(top,slot,v){
 if(v>top[slot]){top[slot+2]=top[slot+1];top[slot+1]=top[slot];top[slot]=v;}
 else if(v>top[slot+1]){top[slot+2]=top[slot+1];top[slot+1]=v;}
 else if(v>top[slot+2])top[slot+2]=v;
}
// Straight-lane specialization. Current measured ranges elect among physical
// velocity hypotheses by predicting which past upper ellipses the current ray
// could touch. All geometry here is relative to the initial measured survey.
export class RoadBank{
 constructor(starts,weights){
  this.q=starts.map(p=>p.slice());this.w=weights;this.t=0;this.history=[];this.x=0;this.hidden=Array(32).fill(0);this.heard=false;
  const meanX=starts.reduce((s,p)=>s+p[0],0)/starts.length;this.pairs=[];
  for(let i=0;i<starts.length;i++)for(let j=i+1;j<starts.length;j++){
   const a=starts[i],b=starts[j];this.pairs.push({i,j,ax:a[0]-meanX,bx:b[0]-meanX,ay:a[1],by:b[1],cx:(a[0]+b[0])/2-meanX,cy:(a[1]+b[1])/2,dx:a[0]-b[0],dy:a[1]-b[1]});
  }
  this.cross=weights.enc.w[0].length===74;
  this.lags=this.cross?[2,4,7,10,14,19,24]:[2,4,7,10,14];
  this.speeds=this.cross?[.3,.5,.7,.9,1.1,1.3,1.5,1.7]:[.35,.55,.75,.95,1.15,1.35,1.55];
  this.grid=Array.from({length:81},(_,i)=>-30+.6*i);
 }
 step(edges){
  const t=this.t++,np=this.pairs.length,frame=this.pairs.map(({i,j})=>edges[i][j][4]?edges[i][j][0]:0);
  this.history.push(frame);if(this.history.length>25)this.history.shift();
  const ranks=this.cross?[0,2,3]:[0,2],fields=ranks.map(()=>[[],[],[]]);
  for(const v of this.speeds){
   const tops=new Float64Array(3*81).fill(-1e4),counts=new Uint16Array(81),own=this.cross?new Float64Array(np*81).fill(-1e4):null;
   for(const lag of this.lags){
    if(t<lag)continue;const old=this.history[this.history.length-1-lag];
    for(let p=0;p<np;p++){
     const r=old[p],a=this.pairs[p],vv=(r*r-a.dx*a.dx-a.dy*a.dy)/4;if(!r||vv<=.01)continue;
     const aa=vv+a.dx*a.dx/4,cc=vv+a.dy*a.dy/4,ex=a.dx*a.dy/4;
     for(let h=0;h<this.grid.length;h++){
      const u=this.grid[h]-a.cx+lag*v,rad=1-u*u/aa;if(rad<=0)continue;
      const y=a.cy+ex*u/aa+Math.sqrt(Math.max(0,(cc-ex*ex/aa)*rad));
      counts[h]++;insert(tops,h*3,y);if(own)own[p*81+h]=Math.max(own[p*81+h],y);
     }
    }
   }
   let best,second,owner;
   if(own){
    best=new Float64Array(81).fill(-1e4);second=new Float64Array(81).fill(-1e4);owner=new Int16Array(81).fill(-1);
    for(let p=0;p<np;p++)for(let h=0;h<81;h++){const y=own[p*81+h];if(y>best[h]){second[h]=best[h];best[h]=y;owner[h]=p;}else if(y>second[h])second[h]=y;}
   }
   for(const [j,rank] of ranks.entries()){
    let sum=0,cost=0,mass=0;
    for(let p=0;p<np;p++){const r=frame[p];if(!r)continue;const a=this.pairs[p];let min=1e4,idx=-1;
     for(let h=0;h<81;h++){
      const y=rank===3?(owner[h]===p?second[h]:best[h]):tops[h*3+rank];if(rank===3?y<=-9990:counts[h]<=rank)continue;
      const x=this.grid[h],f=Math.hypot(x-a.ax,y-a.ay)+Math.hypot(x-a.bx,y-a.by);
      if(f<min){min=f;idx=h;}
     }
     if(min>=500||idx<=1||idx>=79)continue;const e=Math.max(-6,Math.min(6,min-r));sum+=e;cost+=Math.min(3,Math.abs(e));mass++;
    }
    const den=Math.max(1,mass);fields[j][0].push(sum/den);fields[j][1].push(cost/den);fields[j][2].push(den/np);
   }
  }
  const x=fields.flat(2);x.push(t/99,frame.filter(v=>v>0).length/np);
  const enc=linear(x,this.w.enc).map(z=>Math.max(0,z)),g=this.w.gru,prev=this.hidden;
  const a=linear(enc,{w:g.weight_ih_l0,b:g.bias_ih_l0}),b=linear(prev,{w:g.weight_hh_l0,b:g.bias_hh_l0});
  this.hidden=prev.map((old,k)=>{
   const r=1/(1+Math.exp(-a[k]-b[k])),z=1/(1+Math.exp(-a[k+32]-b[k+32]));
   return z*old+(1-z)*Math.tanh(a[k+64]+r*b[k+64]);
  });
  this.heard||=frame.some(v=>v>0);
  const [speed,shift]=linear(this.hidden,this.w.out).map(v=>this.heard?Math.tanh(v):0),c=12*shift;
  if(t)this.x+=Math.max(.015,this.w.speed+.35*speed+c-this.last);this.last=c;
  return this.q.map(([x,y])=>[x+this.x,y]);
 }
}

// In the one-anchor condition a causal metric estimator supplies the formation.
// Refresh it at the three epochs used by training; preceding reported states
// stay fixed even when the current formation can be registered more accurately.
export class MetricSpeed{
 constructor(weights){this.weights=weights;this.t=0;}
 step(q,e){
  if(!this.bank)this.bank=new RoadBank(q,this.weights);
  else if(this.t===13||this.t===37)this.bank.pairs=new RoadBank(q,this.weights).pairs;
  const predicted=this.bank.step(e),centre=predicted.reduce((v,p)=>v+p[0],0)/q.length;
  const mx=q.reduce((v,p)=>v+p[0],0)/q.length,raw=q.map(p=>p[0]-mx+centre);
  const x=raw.map((v,j)=>this.last?this.last[j]+Math.max(.015,v-this.raw[j]):q[j][0]);
  this.raw=raw;this.last=x;this.t++;
  return q.map((p,j)=>[x[j],p[1]]);
 }
}
