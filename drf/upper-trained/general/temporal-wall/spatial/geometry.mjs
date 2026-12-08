// Grid coordinates (x,y) in metres. Accumulators see estimated foci and current
// identified reflected lengths only. No true wall or trip endpoint is an input.
const W=101, B=321, low=-40, dy=.5, angles=Array.from({length:23},(_,i)=>(i-11)*.105);
const clamp=(v,a,b)=>Math.min(b,Math.max(a,v));
const zeros=()=>new Float32Array(W*B);
const midpoint=(a,b)=>.5*(a+b);
const quantile=(s,p)=>s[Math.floor((s.length-1)*p)];
function ellipse(a,b,r) {
  const dx=b[0]-a[0],dy=b[1]-a[1],minor=(r*r-dx*dx-dy*dy)*.25;
  if(!(minor>.001))return null;
  const xx=minor+.25*dx*dx;
  return {cx:midpoint(a[0],b[0]),cy:midpoint(a[1],b[1]),xx,radius:Math.sqrt(xx),slope:.25*dx*dy/xx,height:r*.5*Math.sqrt(minor/xx),r};
}
function ordinate(e,x) {
  const d=x-e.cx, h=1-d*d/e.xx;
  if(h<.025)return NaN;
  return e.cy+e.slope*d+e.height*Math.sqrt(h);
}
function vote(grid,x,y,w) {
  const index=(y-low)/dy,bin=Math.floor(index);
  if(bin<1||bin>=B-2||!Number.isFinite(w))return;
  const l=index-bin,k=x*B+bin;
  grid[k]+=w*(1-l);grid[k+1]+=w*l;
}
function histogram(grid,x) {
  const start=x*B;
  let total=0;for(let b=0;b<B;b++)total+=grid[start+b];
  if(total<1e-6)return null;
  let sum=0,j=0;const qs=[.25,.5,.8,.93,.975,.995],res=[];
  for(let b=0;b<B&&j<qs.length;b++){
    sum+=grid[start+b];
    while(j<qs.length && sum>=total*qs[j]){res.push(low+b*dy);j++;}
  }
  let peak=0,max=0;
  for(let b=2;b<B-2;b++){
    const m=grid[start+b]+.76*(grid[start+b-1]+grid[start+b+1])+.36*(grid[start+b-2]+grid[start+b+2]);
    if(m>max){max=m;peak=b;}
  }
  return {q:res,peak:low+dy*peak,max,total};
}
export function sampleCurves(curves) {
  const q=new Array(W).fill(NaN);
  for(const run of curves??[])for(let i=1;i<run.length;i++){
    const [a,b]=[run[i-1],run[i]],dx=b[0]-a[0];if(!(dx>0))continue;
    for(let x=Math.max(0,Math.ceil(a[0]));x<=Math.min(W-1,Math.floor(b[0]));x++)q[x]=a[1]+(b[1]-a[1])*(x-a[0])/dx;
  }
  return q;
}
function runs(y) {
  const lines=[];let run=[];
  for(let x=0;x<=W;x++){
    if(x<W&&Number.isFinite(y[x]))run.push([x,y[x]]);
    else {if(run.length>1)lines.push(run);run=[];}
  }
  return lines;
}
// Each tree is a plane with normal (sin(a),cos(a)); each bistatic ellipse
// gives its own line intercept. Retain angles where inter-pair intercepts agree.
function planes(edges,grid) {
  if(edges.length<2)return;
  const subset=edges.length>20?edges.filter((_,j)=>j%2===0):edges;
  const scores=angles.map(theta=>{
    const nx=Math.sin(theta),ny=Math.cos(theta),tx=ny,ty=-nx,cs=[];
    for(const e of subset){
      const {a,b,r}=e,d=tx*(a[0]-b[0])+ty*(a[1]-b[1]),h=r*r-d*d;
      if(h>0)cs.push((nx*(a[0]+b[0])+ny*(a[1]+b[1])+Math.sqrt(h))*.5);
    }
    if(cs.length<2)return null;
    cs.sort((a,b)=>a-b);const c=quantile(cs,.5),err=cs.map(v=>Math.abs(v-c)).sort((a,b)=>a-b);
    const cost=quantile(err,.6)+.15*(quantile(cs,.9)-quantile(cs,.1))+(subset.length-cs.length)/subset.length;
    return {nx,ny,tx,ty,c,cost,theta};
  }).filter(Boolean).sort((a,b)=>a.cost-b.cost);
  if(!scores.length)return;
  const best=scores[0],next=scores.find(a=>Math.abs(a.theta-best.theta)>.19);
  for(const trial of [best,next].filter(Boolean)){
    const {nx,ny,tx,ty,c,cost}=trial;
    for(const {a,b,r} of subset){
      const sa=c-nx*a[0]-ny*a[1],sb=c-nx*b[0]-ny*b[1];if(sa<=0||sb<=0)continue;
      const ta=tx*a[0]+ty*a[1],tb=tx*b[0]+ty*b[1],coord=(sb*ta+sa*tb)/(sa+sb);
      const rx=tx*coord+nx*c, ry=ty*coord+ny*c;
      const resid=r-Math.hypot(ta-tb,sa+sb);
      const weight=Math.exp(-Math.min(10,.4*cost*cost+.28*resid*resid))/subset.length;
      for(let x=Math.max(0,Math.ceil(rx-4));x<=Math.min(W-1,Math.floor(rx+4));x++){
        vote(grid,x,ry-nx/ny*(x-rx),weight*Math.exp(-.1*(x-rx)**2));
      }
    }
  }
}
export class BistaticWallEvidence {
  constructor(){this.tangent=zeros();this.plane=zeros();this.envelope=zeros();this.history=[];this.xMin=Infinity;this.xMax=-Infinity;}
  observe(wire,poses) {
    if(!poses?.every(p=>p&&p.every(Number.isFinite)))return;
    const first=[],current=new Map();
    for(const {i,j,paths} of wire.configs){
      const a=poses[i-1],b=poses[j-1],rs=paths.map(z=>z.dHat).filter(r=>r>0&&Number.isFinite(r)).sort((a,b)=>a-b);
      const group=rs.slice(0,3).map(r=>ellipse(a,b,r)).filter(Boolean);if(!group.length)continue;
      const key=i*128+j;current.set(key,group);const e=group[0];first.push({a,b,r:e.r});
      this.xMin=Math.min(this.xMin,e.cx);this.xMax=Math.max(this.xMax,e.cx);
      const prior=this.history.length>=3?this.history[0]?.get(key):null;
      for(let j=0;j<group.length;j++){
        const arc=group[j], weight=(j? .38:1)/(poses.length-1), old=prior?.reduce((b,x)=>!b||Math.abs(x.r-arc.r)<Math.abs(b.r-arc.r)?x:b,null);
        for(let x=Math.max(0,Math.ceil(arc.cx-arc.radius));x<=Math.min(W-1,Math.floor(arc.cx+arc.radius));x++){
          const y=ordinate(arc,x);if(!Number.isFinite(y))continue;
          if(!j)vote(this.envelope,x,y,weight);
          if(!old)continue;const y0=ordinate(old,x);if(!Number.isFinite(y0))continue;
          const drift=Math.abs(y-y0),dx=x-arc.cx;
          // A locally stationary moving ellipse passes close to the reflector.
          const slope=arc.slope-arc.height*dx/(arc.xx*Math.sqrt(1-dx*dx/arc.xx));
          if(drift<3 && Math.abs(slope)<3)
            vote(this.tangent,x,y,weight*Math.exp(-.5*(drift/.8)**2)/(1+.18*slope*slope));
        }
      }
    }
    this.history.push(current);if(this.history.length>4)this.history.shift();planes(first,this.plane);
  }
  read(native) {
    const baseline=sampleCurves(native),out=[];
    for(let x=0;x<W;x++) {
      const env=histogram(this.envelope,x),tan=histogram(this.tangent,x),plane=histogram(this.plane,x);
      if(!env || x<this.xMin-8 || x>this.xMax+8){out.push(null);continue;}
      out.push({env,tan,plane,native:baseline[x]});
    }
    return {cols:out,baseline,tangent:this.tangent,plane:this.plane,envelope:this.envelope,native};
  }
}
export function blendCurves(view,y,alpha) {
  // Preserve uncorroborated parts of the native map. New segments require at least
  // two physical-evidence columns. A missing native ordinate uses the candidate.
  const out=view.baseline.map((v,i)=>Number.isFinite(y[i])?(Number.isFinite(v)?v+alpha*(y[i]-v):y[i]):v);
  return runs(out);
}
export function ridge(view,kind) {
  // Dynamic program over ordinate and previous slope. Up to 7 slopes * 321
  // heights per x. Histogram observations are causal and dimensionless after scaling.
  const impulses=[-4,-2,-1,0,1,2,4],S=impulses.length,sz=B*S,pred=new Int8Array(W*sz);
  const result=new Array(W).fill(NaN);let current=new Float32Array(sz),next=new Float32Array(sz);
  let first=-1;
  for(let x=0;x<=W;x++){
    const col=view.cols[x];
    if(!col){
      if(first>=0){let ix=0;for(let i=1;i<sz;i++)if(current[i]>current[ix])ix=i;
        for(let j=x-1;j>=first;j--){const b=Math.floor(ix/S),s=ix%S;result[j]=low+b*dy;
          ix=(b-impulses[s])*S+pred[j*sz+ix];}first=-1;}
      continue;
    }
    const {env,tan,plane}=col,local=x*B;
    for(let b=0;b<B;b++){
      const y=low+dy*b;
      if(y<env.q[1]-7||y>env.q[5]+12){next.fill(-1e8,b*S,(b+1)*S);continue;}
      function likelihood(arr,h){
        if(!h||b<1||b>=B-1)return 0;
        return Math.log1p(9*(arr[local+b]+.7*(arr[local+b-1]+arr[local+b+1]))/(h.max+.00001));
      }
      const ev=likelihood(view.tangent,tan),pv=likelihood(view.plane,plane),lo=Math.max(0,env.q[4]-y);
      const native=Number.isFinite(col.native)?Math.min(9,Math.abs(y-col.native)):0;
      const unary=(kind==='tangent'?ev*1.7:kind==='plane'?pv*1.9:ev+pv)-.16*lo-.055*Math.abs(y-env.q[4])-(kind==='fusion'?.20:0)*native;
      for(let s=0;s<S;s++){
        const i=b*S+s;
        if(first<0){next[i]=unary;continue;}
        const prevB=b-impulses[s];if(prevB<0||prevB>=B){next[i]=-1e8;continue;}
        let best=-1e8,arg=0;
        for(let j=0;j<S;j++){
          const val=current[prevB*S+j]-.16*Math.abs(impulses[j]-impulses[s])-.07*Math.abs(impulses[s]);
          if(val>best){best=val;arg=j;}
        }
        next[i]=best+unary;pred[x*sz+i]=arg;
      }
    }
    [current,next]=[next,current];if(first<0)first=x;
  }
  return result;
}
