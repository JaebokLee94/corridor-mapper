// Online orientation hypotheses over the entrance distribution learned from fit
// scenes. Project centered range-MDS points onto each candidate longitudinal
// axis. Weight the feasible entrance ranks by range geometry and causal tracks.
const avg=a=>a.reduce((s,v)=>s+v,0)/a.length;
const axes=Array.from({length:180},(_,i)=>[Math.cos(i*Math.PI/90),Math.sin(i*Math.PI/90)]);
export class EntranceRegistration{
 constructor(centres,prior,anchor){this.centres=centres;this.knots=prior.knots;this.a=anchor;this.frame=0;this.history=new Map();}
 step(net,shape){
  const i=this.frame++,n=net.length,xx=shape.map(p=>p[0]),yy=shape.map(p=>p[1]),x0=avg(xx),y0=avg(yy);
  const base=Math.min(Math.floor(i/5),this.knots.length-2),u=this.knots[base],v=this.knots[base+1],w=Math.min(1,(i-u[0])/(v[0]-u[0])),at=j=>(1-w)*u[j]+w*v[j];
  const amp=at(1),startX=this.a[0]*amp+at(2),pace=at(3);
  const midY=avg(net.map(p=>p[1])),midX=avg(net.map(p=>p[0]));
  this.netY??=midY;
  const cols=this.centres,ac=cols.reduce((j,x,k)=>Math.abs(x-this.a[0])<Math.abs(cols[j]-this.a[0])?k:j,0);
  const sep=(cols.at(-1)-cols[0])/4;
  const alts=new Map();
  for(const [c,s] of axes){
   const x=xx.map((v,j)=>(v-x0)*c+(yy[j]-y0)*s),y=xx.map((v,j)=>(yy[j]-y0)*c-(v-x0)*s);
   let errA=0,errB=0;for(let j=0;j<n;j++){const z=net[j][1]-midY;errA+=Math.min(25,(y[j]-z)**2);errB+=Math.min(25,(-y[j]-z)**2);}
   const flip=errA<=errB?1:-1,shapeScore=Math.min(errA,errB)/n;
   let cost=.09*shapeScore,key=0;const target=[];
   for(let j=0;j<n;j++){
    const delta=x[j]-x[0],rank=Math.max(0,Math.min(4,Math.round(ac+delta/(sep*amp))));
    const offset=(cols[rank]-cols[ac])*amp;
    cost+=(delta-offset)**2/(n*(.20+2*pace**2))+.035*Math.min(40,(x[j]-net[j][0]+midX)**2)/n;
    target.push(offset);key=key*5+rank;
   }
   const known=alts.get(key);
   if(!known||cost<known.cost)alts.set(key,{key,cost,x,y,flip,target});
  }
  let lowest=Infinity;
  for(const mode of alts.values()){
   const past=this.history.get(mode.key)??3;
   mode.rank=.8*past+.2*mode.cost;
   mode.logCost=mode.cost+.8*mode.rank;
   lowest=Math.min(lowest,mode.logCost);
  }
  const fY=this.offset??this.a[1]-midY;
  const q=net.map(()=>[0,0]);let sum=0;
  for(const a of alts.values()){
   const w=Math.exp(-2.2*(a.logCost-lowest));sum+=w;
   const cy=this.offset==null?this.a[1]-a.y[0]*a.flip:midY+fY;
   for(let j=0;j<n;j++){
    const path=startX+.78*a.target[j]+.22*(a.x[j]-a.x[0]);
    q[j][0]+=w*path;q[j][1]+=w*(cy+a.flip*a.y[j]);
   }
  }
  for(const p of q){p[0]/=sum;p[1]/=sum;}
  if(this.offset==null)this.offset=avg(q.map(p=>p[1]))-midY;
  for(const [key,score] of this.history){if(!alts.has(key))this.history.set(key,.82*score+1.25);}
  for(const a of alts.values())this.history.set(a.key,a.rank);
  const out=q.map((p,j)=>[Math.max(this.last?this.last[j][0]+.015:-Infinity,.8*p[0]+.2*net[j][0]),.45*p[1]+.55*net[j][1]]);
  this.last=out;return out;
 }
}
