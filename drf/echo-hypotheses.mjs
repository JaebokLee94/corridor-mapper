import {envelope,accumulate,mapFeatures} from './echo-register.mjs?v=20261214-recover';
import {cell,dense} from './wide-motion.mjs?v=20261214-direct';
import progress from './direct-motion-weights.mjs?v=20261214-direct';
import w from './echo-hypotheses-weights.mjs?v=20261214-recover';

const offsets=[];
for(const dx of [-2.5,0,2.5])for(const dy of [-1,0,1])for(const a of [-.08,0,.08])
  offsets.push([dx,dy,a,Math.cos(a),Math.sin(a)]);

// Inputs per scan: baseline poses [n,2] (m), links [i,j,d,...sorted echoes] (m).
// Returns 3x27 scalar features (loss, signed residual, scaled posterior).
// H=27, G<=51 occupied knots, E links. O(H G (n+E)) work, O((8+n) G+H) state.
export function hypothesisBank(n){
  const H=offsets.length,history=[],mass=new Float64Array(H).fill(1/H);
  const dist=Array.from({length:n},()=>new Float64Array(51));
  return (poses,pairs)=>{
    const features=Array(3*H).fill(0);
    const links=pairs.filter(p=>p[3]>0);
    const xs=[],ys=[];
    for(let k=0;k<=50;k++){
      let y=-Infinity;
      for(const {scan} of history)if(scan[k])y=Math.max(y,scan[k][0]);
      if(y>-Infinity){xs.push(2*k);ys.push(y);}
    }
    if(links.length&&xs.length){
      // Forecast from completed scans only. Rotation keeps all direct ranges
      // unchanged, so only reflected paths distinguish these offsets.
      const last=history.at(-1).p,older=(history.at(-3)??history[0]).p;
      const p=last.map(([x,y],i)=>[x+.5*(x-older[i][0]),y+.5*(y-older[i][1])]);
      const cx=p.reduce((a,q)=>a+q[0],0)/n,cy=p.reduce((a,q)=>a+q[1],0)/n;
      for(let h=0;h<H;h++){
        const [dx,dy,,c,s]=offsets[h];
        for(let i=0;i<n;i++){
          const u=p[i][0]-cx,v=p[i][1]-cy;
          const x=cx+dx+c*u-s*v,y=cy+dy+s*u+c*v;
          for(let k=0;k<xs.length;k++){
            const a=x-xs[k],b=y-ys[k];
            dist[i][k]=Math.sqrt(a*a+b*b);
          }
        }
        // Shortest bistatic path with both legs meeting at the same knot.
        let loss=0,bias=0;
        for(const [i,j,,r] of links){
          const a=dist[i],b=dist[j];
          let length=Infinity;
          for(let k=0;k<xs.length;k++)length=Math.min(length,a[k]+b[k]);
          const e=(length-r)/2;
          loss+=Math.log1p(e*e);
          bias+=Math.max(-4,Math.min(4,e));
        }
        features[h]=loss/links.length;
        features[h+H]=bias/links.length;
      }
    }
    // Persistence with a uniform reset component lets weak modes recover.
    let sum=0;
    for(let h=0;h<H;h++){
      const prior=.72*mass[h]+.28/H;
      mass[h]=prior*Math.exp(-3*features[h]);
      sum+=mass[h];
    }
    for(let h=0;h<H;h++){
      mass[h]/=sum;
      features[h+2*H]=H*mass[h]-1;
    }
    history.push({p:poses.map(q=>q.slice()),scan:envelope(poses,pairs,2)});
    if(history.length>8)history.shift();
    return {features:features.map(x=>Math.max(-5,Math.min(5,x)))};
  };
}

const avg=a=>a.reduce((sum,x)=>sum+x,0)/a.length;
const clip=x=>Math.max(-5,Math.min(5,x));
const head=(key,z)=>dense(z,w[key+'.weight'],w[key+'.bias']);

// One received scan: p [n,2] in metres, pairs [i,j,d,...echoes], time t (1-based).
// Filter the 27 pre-update prediction errors with the current formation geometry.
// A single SE(2) correction preserves inter-vehicle ranges. Spatial recurrence is
// across observed x at a fixed time. No earlier vehicle output is overwritten.
// After range scoring, work O(E*G + H^2) per scan and O(G*H^2) per map readout,
// state O(G*H + H + n), for E pairs, G=101 knots, H=48 recurrent channels.
export function hypotheses(n){
  const score=hypothesisBank(n),filter=cell(w,'filt',1);
  const grid=Array.from({length:101},()=>[new Float64Array(8),new Float64Array(8),
    new Float64Array(8),new Float64Array(97)]);
  let last;
  function map(curves){
    const wall=Array(101).fill(21);
    for(const line of curves)for(const [x,y] of line)wall[x]=y;
    const features=mapFeatures(grid,n,wall);
    for(const [x,row] of grid.entries()){
      const m=row[3],den=Math.max(.01,m[96]);
      for(let j=0;j<96;j++)features[x].push(clip(m[j]/den));
    }
    const left=cell(w,'sl',1),right=cell(w,'sr',1);
    const l=features.map(f=>left(f,0).slice());
    for(let x=100;x>=0;x--)wall[x]+=2*head('out',[...l[x],...right(features[x],0)])[0];
    return curves.map(line=>line.map(([x])=>[x,wall[x]]));
  }
  return {step(p,pairs,t,curves){
    const {features}=score(p,pairs);
    const cx=avg(p.map(q=>q[0])),cy=avg(p.map(q=>q[1]));
    const x=p.map(q=>q[0]-cx),y=p.map(q=>q[1]-cy);
    const u=p.map(([a,b],i)=>last?[a-last.p[i][0],b-last.p[i][1]]:[0,0]);
    const vx=last?cx-last.cx:0,vy=last?cy-last.cy:0;
    const obs=[(cx-progress.mx[n][t-1])/6,(cy+5)/10,vx/2,vy/2,(vx-(last?.vx??0))/2,(vy-(last?.vy??0))/2,
      avg(x.map((a,i)=>a*y[i]))/80,avg(x.map(Math.abs))/10,avg(y.map(Math.abs))/10,
      Math.max(...x)/15,Math.min(...x)/15,Math.max(...y)/15,Math.min(...y)/15,
      avg(u.map(a=>Math.abs(a[0])))/2,avg(u.map(a=>Math.abs(a[1])))/2,
      avg(u.map(([a,b],i)=>x[i]*b-y[i]*a))/20,t/100,1/n,pairs.filter(q=>q[3]>0).length/pairs.length];
    const h=filter([...obs.map(clip),...features],0);
    let [dx,dy,a]=head('step',h);
    dx*=2;a*=.06;
    last={p,cx,cy,vx,vy};
    const c=Math.cos(a),s=Math.sin(a);
    const poses=t===1?p:x.map((z,i)=>[cx+dx+c*z-s*y[i],cy+dy+s*z+c*y[i]]);
    const scan=envelope(poses,pairs,1);
    accumulate(grid,scan,cx+dx);
    for(const [k,hit] of scan.entries())if(hit){
      const b=hit[1],mass=1/(1+6*b*b)**2,m=grid[k][3],d=(k-cx-dx)/14;
      m[96]+=mass;
      for(let j=0;j<48;j++){
        const v=mass*h[j];
        m[j]+=v;m[48+j]+=v*d;
      }
    }
    return {poses,curves:curves?map(curves):undefined};
  }};
}
