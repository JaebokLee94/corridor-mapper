import weights from './wide-motion-weights.mjs?v=20261213-wide-fit';
import {readEchoLinks} from './slam-echo-only.mjs?v=20261214-register&geom=2';
import {EchoSpline} from './echospline.mjs?v=20261213-cache&accuracy=20261212';

// Fit node clearances to current bistatic ranges using a local planar approximation.
// Echo only: r_ij ≈ h_i+h_j. Direct: log((r²-d²)/4) ≈ log(h_i)+log(h_j).
// Inputs are measured pairs [i,j,d,...echoes] in metres, zero-based endpoints.
// Ridge fills missing edges. Cost O(n³), memory O(n²), n in {3,10}.
function clearances(n,edges,direct){
  const rows=edges.filter(e=>e.length>3).map(([i,j,d,r])=>[i,j,direct?Math.log(Math.max(1,(r*r-d*d)/4)):r]);
  const mean=rows.length?rows.reduce((a,e)=>a+e[2],0)/(2*rows.length):direct?Math.log(25):25;
  const A=Array.from({length:n},(_,i)=>{
    const a=new Float64Array(n+1);
    a[i]=.03;a[n]=.03*mean;
    return a;
  });
  for(const [i,j,v] of rows){
    A[i][i]++;A[j][j]++;A[i][j]++;A[j][i]++;
    A[i][n]+=v;A[j][n]+=v;
  }
  for(let i=0;i<n;i++)for(let j=i+1;j<n;j++){
    const q=A[j][i]/A[i][i];
    for(let k=i+1;k<=n;k++)A[j][k]-=q*A[i][k];
  }
  const h=[];
  for(let i=n-1;i>=0;i--){
    let b=A[i][n];
    for(let k=i+1;k<n;k++)b-=A[i][k]*h[k];
    h[i]=b/A[i][i];
  }
  return h.map(z=>Math.max(0,Math.min(75,direct?Math.exp(z):z)));
}
const avg=a=>a.reduce((x,y)=>x+y,0)/(a.length||1);
function stats(a){
  if(!a.length)return [0,0,0,0];
  const m=avg(a);
  return [m,Math.min(...a),Math.max(...a),Math.sqrt(avg(a.map(v=>(v-m)**2)))];
}
function motionFeatures(n,direct){
  let history=[],start,initial;
  return (edges,t,starts)=>{
    const h=clearances(n,edges,direct),s=direct?clearances(n,edges,false):h;
    const rows=Array.from({length:n},()=>[]);
    for(const [i,j,d,r,r2] of edges){
      const dx=Math.sqrt(Math.max(0,d*d-(h[i]-h[j])**2));
      const err=r?Math.min(20,Math.max(-20,r-Math.sqrt(d*d+4*h[i]*h[j]))):0;
      const a={d,r,dx,gap:r2?r2-r:0,err};
      rows[i].push(a);rows[j].push(a);
    }
    start??=starts;initial??=h;
    const last=history.at(-1)??h,prev=history[0]??h;
    if(history.length===4)history.shift();
    history.push(h);
    const m=avg(h),mh=avg(last);
    return rows.map((row,i)=>{
      const ee=row.filter(e=>e.r>0),known=!direct||i===0;
      return [Number(direct),1/n,(t-1)/100,Math.exp((1-t)/8),Number(known),known?start[i][0]:0,known?start[i][1]:0,
        start[0][1],h[i],initial[i],s[i]-h[i],m,h[i]-m,h[i]-last[i],h[i]-prev[i],m-mh,ee.length/(n-1),avg(ee.map(e=>e.gap)),
        ...stats(ee.map(e=>e.r)),...stats(ee.map(e=>e.err)),...stats(row.map(e=>e.d)),...stats(row.map(e=>e.dx))];
    });
  };
}

const sigmoid=x=>1/(1+Math.exp(-x));
function dense(x,w,b){
  return w.map((row,k)=>{
    let z=b[k];
    for(let j=0;j<row.length;j++)z+=x[j]*row[j];
    return z;
  });
}
function cell(w,key,n){
  const a=w[key+'.bias_ih_l0'],b=w[key+'.bias_hh_l0'],m=a.length/3;
  const state=Array.from({length:n},()=>new Float64Array(m));
  return (x,i)=>{
    const h=state[i];
    const u=dense(x,w[key+'.weight_ih_l0'],a),v=dense(h,w[key+'.weight_hh_l0'],b);
    for(let k=0;k<m;k++){
      const r=sigmoid(u[k]+v[k]),g=sigmoid(u[k+m]+v[k+m]);
      h[k]=g*h[k]+(1-g)*Math.tanh(u[k+2*m]+r*v[k+2*m]);
    }
    return h;
  };
}
// Encode each vehicle's measured links, pool contemporaneous messages and
// recover a local wall profile and its uncertainty with a second causal GRU.
// Work O(n*w²) and state O(n*w), w<=64.
function recurrent(n,direct,w){
  const encoder=cell(w,'encoder',n),decoder=cell(w,'decoder',n);
  const features=motionFeatures(n,direct);
  return (edges,t,starts)=>{
    const rows=features(edges,t,starts);
    const hidden=rows.map((row,i)=>encoder(row.map((x,k)=>Math.max(-5,Math.min(5,(x-w.mu[k])*w.inv[k]))),i));
    const pooled=Array.from(hidden[0],(_,k)=>hidden.reduce((a,h)=>a+h[k],0)/n);
    return hidden.map((h,i)=>dense(decoder([...h,...pooled],i),w['head.weight'],w['head.bias']));
  };
}
function predict(n,direct,w){
  const run=recurrent(n,direct,w);
  return (edges,t,starts)=>{
    const x=w.intercept+w.slope*((t-1)/100);
    return run(edges,t,starts).map(([dx,dy,l,y,r,s],i)=>({
      pose:t===1&&(!direct||i===0)?starts[i].slice():[x+10*dx,10*dy-5],
      wall:[21+5*l,21+5*y,21+5*r],weight:Math.exp(-Math.max(-2,Math.min(2,s)))
    }));
  };
}
// Direct-only damped projection of the neural proposal onto pair distances.
// Simultaneous gradient steps preserve the centroid except for the initial V1 anchor.
function refine(pairs,prior,t,gain){
  let p=prior;
  if(!gain)return p;
  for(let step=0;step<12;step++){
    const q=p.map(([x,y],i)=>[x+(prior[i][0]-x)*(1-gain),y+(prior[i][1]-y)*(1-gain)]);
    for(const [i,j,d] of pairs){
      const dx=p[i][0]-p[j][0],dy=p[i][1]-p[j][1],r=Math.hypot(dx,dy);
      const a=gain*(Math.max(.0001,d)/Math.max(.0001,r)-1)/p.length;
      q[i][0]+=a*dx;q[i][1]+=a*dy;q[j][0]-=a*dx;q[j][1]-=a*dy;
    }
    if(t===1)q[0]=prior[0].slice();
    p=q;
  }
  return p;
}
// Each local height window votes at its estimated coordinates. Truncated Gaussian
// weights (within 3 bandwidths) leave disconnected support separated.
// Storage O(L), L is the number of covered 1 m knots. No route endpoints.
function voting(bw,sides){
  const grid=new Map();
  return {
    add({pose,wall,weight}){
      for(let k=0;k<3;k++){
        const x=pose[0]+7*(k-1),w=weight*(k===1?1:sides);
        if(w<=0)continue;
        for(let i=Math.ceil(x-3*bw);i<=x+3*bw;i++){
          const a=w*Math.exp(-.5*((x-i)/bw)**2);
          if(!grid.has(i))grid.set(i,[0,0]);
          const m=grid.get(i);m[0]+=a*wall[k];m[1]+=a;
        }
      }
    },
    curves(){
      const c=[];
      let q=[];
      for(const i of [...grid.keys()].sort((x,y)=>x-y)){
        const [h,z]=grid.get(i);
        if(z<.4)continue;
        if(q.length && q.at(-1)[0]+1<i){if(q.length>1)c.push(q);q=[];}
        q.push([i,h/z]);
      }
      if(q.length>1)c.push(q);
      return c;
    }
  };
}

function edgesFor(packet,n,direct){
  const ix=(i,j)=>Math.min(i,j)*n+Math.max(i,j);
  const ranges=new Map();
  if(direct){
    if(!Array.isArray(packet.slamDirectRanges))throw new RangeError('Direct distances required');
    for(const {i,j,dHat} of packet.slamDirectRanges){
      const key=ix(i-1,j-1);
      if(!Number.isInteger(i)||!Number.isInteger(j)||Math.min(i,j)<1||Math.max(i,j)>n||
        i===j||ranges.has(key)||!Number.isFinite(dHat))throw new RangeError('Invalid direct pair');
      ranges.set(key,dHat);
    }
  }
  return readEchoLinks(packet.configs,n).map(({i,j,paths})=>{
    const d=direct?ranges.get(ix(i,j)):0;
    if(!Number.isFinite(d))throw new RangeError('Missing direct distance');
    return [i,j,d,...paths.map(p=>p.dHat)];
  });
}
// Fuse only physically supported EchoSpline segments with local recurrent
// predictions. Weight excludes unsupported gaps from the physical update.
function blend(c,physical,alpha){
  if(!alpha)return c;
  return c.map(line=>line.map(([x,y])=>{
    for(const q of physical){
      if(q.length<2 || x<q[0][0] || x>q.at(-1)[0])continue;
      let i=0,j=q.length-1;
      while(i+1<j){const m=(i+j)>>1;if(q[m][0]<x)i=m;else j=m;}
      const h=q[i][1]+(q[j][1]-q[i][1])*(x-q[i][0])/(q[j][0]-q[i][0]);
      return [x,y+alpha*(h-y)];
    }
    return [x,y];
  }));
}

// Consecutive one-based range packets and first-frame survey -> [V,2] in m,
// supported upper-wall polylines. Never receives the speed setting or generator.
export function makeWideMotion({vehicles:n,rightMethod,snapshots}){
  const direct=rightMethod==='spline-slam-range';
  const run=predict(n,direct,weights),v=voting(2,.5);
  const spline=new EchoSpline({side:'upper',support:3});
  let starts,last=0,curves=[];
  return {step(packet){
    const t=packet.t;
    if(t!==last+1||t>snapshots)throw new RangeError('Expected consecutive snapshots');
    if(t===1){
      starts=direct?[packet.slamAnchorStart]:packet.slamKnownStarts;
      if(!Array.isArray(starts)||starts.length!==(direct?1:n)||!Array.from(starts).every(
        p=>Array.isArray(p)&&p.length===2&&Number.isFinite(p[0])&&Number.isFinite(p[1])
      ))throw new RangeError('Initial position survey required');
      starts=starts.map(p=>p.slice());
    }
    const edges=edgesFor(packet,n,direct),rows=run(edges,t,starts);
    const poses=refine(edges,rows.map(r=>r.pose),t,direct ? .99 : 0);
    if(edges.some(e=>e.length>3))for(const row of rows)v.add(row);
    spline.observe({t,configs:packet.configs.map(c=>({...c,pHat_i:poses[c.i-1],pHat_j:poses[c.j-1]}))});
    const mapUpdated=t===snapshots||t%5===0;
    if(mapUpdated){
      const physical=spline.estimate().curves;
      const learned=v.curves();
      curves=blend(learned,physical,.25);
    }
    last=t;
    return {t,curveMethod:rightMethod,candidates:[],posePopulation:'all',estimatedPoses:poses,
      curves,mapUpdated,anchorWorld:starts[0].slice(),...(direct?{ambiguous:true}:{knownStartsWorld:starts.map(p=>p.slice())})};
  }};
}

export {cell,dense,edgesFor,refine};
