import {cell,dense,edgesFor,refine} from './wide-motion.mjs?v=20261214-direct';
import {readRanges,recoverRangeShape} from './slam-range-only.mjs?v=20261214-recover&geom=2';
import {hypotheses} from './echo-hypotheses.mjs?v=20261214-recover';
import {echoRegister} from './echo-register.mjs?v=20261214-recover';
import w from './direct-motion-weights.mjs?v=20261214-direct';

const clip=(x,a,b)=>Math.max(a,Math.min(b,x));
const head=(name,h)=>dense(h,w[name+'.weight'],w[name+'.bias']);

// Edge rows are [i,j,d,...sorted echoes] in metres. The direct pair graph
// is complete, with one persistent GRU state per lexicographic unordered pair.
function edgeFeatures(pair,last){
  const [,,d,r=0,s=0,u=0]=pair,c=pair.length-3;
  const q=Math.sqrt(Math.max(0,r*r-d*d)),valid=+(c>0);
  const keep=valid*last.valid;
  return [(d-22)/15,(d-last.d)/2,valid,(r-50)/25*valid,(r-last.r)*keep/3,
    +(c>1),c>1?(s-r)/8:0,+(c>2),c>2?(u-r)/10:0,(q-45)/22*valid,
    (q-last.q)*keep/3,keep].map(x=>clip(x,-4,4));
}

// Accumulate the normalized attention moments over the received prefix.
// A running maximum keeps distant, as yet unseen, knots numerically stable.
// G=101 one-metre knots. O(G*24) state independent of the number of packets.
function wallMemory(){
  const grid=Array.from({length:101},()=>({max:-Infinity,mass:0,s:new Float64Array(50)}));
  let lo=Infinity,hi=-Infinity;
  function vote(x,key){
    lo=Math.min(lo,x-10);hi=Math.max(hi,x+10);
    const conf=clip(key[24],-3,3);
    for(let k=0;k<grid.length;k++){
      const g=grid[k],s=g.s,d=(x-k)/7,z=conf-.5*d*d;
      if(z>g.max){
        const factor=Math.exp(g.max-z);
        g.mass*=factor;
        for(let j=0;j<s.length;j++)s[j]*=factor;
        g.max=z;
      }
      const a=Math.exp(z-g.max);
      g.mass+=a;
      for(let j=0;j<24;j++){
        s[j]+=a*key[j];
        s[j+24]+=a*d*key[j];
      }
      s[48]+=a*d;s[49]+=a*d*d;
    }
  }
  function estimate(){
    const v=grid.map(({mass,s})=>{
      const h=s.map(z=>z/mass);
      h[48]=clip(h[48],-3,3);h[49]=clip(h[49],0,4);
      return h;
    });
    // Each GRU runs across space only. Copy forward states before reusing the cell.
    const left=cell(w,'forwardMap',1),right=cell(w,'backwardMap',1);
    const f=v.map(h=>left(h,0).slice()),wall=[];
    for(let k=v.length-1;k>=0;k--)wall[k]=21+6*head('wall',[...f[k],...right(v[k],0)])[0];
    const line=wall.map((y,x)=>[x,y]).filter(([x])=>x>=lo && x<=hi);
    return {wall,curves:line.length>1?[line]:[]};
  }
  return {vote,estimate};
}

// Current measured pair distances and echoes, V1 surveyed only at t=1.
// Learned elapsed-time prior mx, no speed label. Outputs [N,2] poses in m
// and supported upper-wall polylines. O(N³ + E H² + N G H) per packet plus
// O(G H²) per map update, O((E+N+G)H) state, E=N(N-1)/2, H<=64.
export function makeDirectMotion({vehicles:n,rightMethod,snapshots,echoRegistrationRevision}){
  const bank=echoRegistrationRevision==='echo-hypotheses-20261214'?hypotheses(n):null;
  const registration=(bank || echoRegistrationRevision==='echo-window-20261214')?echoRegister(n,true)
    :echoRegistrationRevision==='echo-register-20261214'?echoRegister(n):null;
  const m=n*(n-1)/2,mx=w.mx[n],map=wallMemory();
  const edge=cell(w,'edge',m),node=cell(w,'node',n),decode=cell(w,'decode',n);
  const previous=[];
  let last=0,anchor,curves=[],seen=false;
  return {step(packet){
    const t=packet.t;
    if(t!==last+1||t>snapshots||t>mx.length)throw new RangeError('Expected consecutive snapshots');
    if(t===1){
      const a=packet.slamAnchorStart;
      if(!Array.isArray(a)||a.length!==2||!Number.isFinite(a[0])||!Number.isFinite(a[1]))
        throw new RangeError('Initial V1 survey required');
      anchor=a.slice();
    }
    const pairs=edgesFor(packet,n,true);
    if(pairs.length!==m)throw new RangeError('Complete Direct pairs required');
    const h=Array.from({length:n},()=>new Float64Array(32));
    for(const [k,pair] of pairs.entries()){
      const [i,j,d,r=0]=pair;
      const now={d,r,q:Math.sqrt(Math.max(0,r*r-d*d)),valid:+(pair.length>3)};
      const z=edge(edgeFeatures(pair,previous[k]??now),k);
      previous[k]=now;
      if(now.valid)seen=true;
      for(let a=0;a<z.length;a++){
        h[i][a]+=z[a]/(n-1);h[j][a]+=z[a]/(n-1);
      }
    }
    const ax=(anchor[0]+10)/4,ay=(anchor[1]+10)/12;
    const y=h.map((v,i)=>node([...v,(t-1)/100,Math.exp((1-t)/10),+(i===0),1/n,ax,ay,i===0?ay:0],i));
    const pooled=new Float64Array(64),messages=y.map(()=>new Float64Array(64));
    for(const v of y)for(let a=0;a<v.length;a++)pooled[a]+=v[a]/n;
    for(const [i,j,d] of pairs){
      const weight=(d-22)/(15*(n-1));
      for(let a=0;a<64;a++){
        messages[i][a]+=weight*y[j][a];messages[j][a]+=weight*y[i][a];
      }
    }
    const rawPoses=y.map((v,i)=>{
      const z=decode([...v,...pooled,...messages[i]],i);
      const [dx,dy]=head('pose',z),x=mx[t-1]+14*dx;
      map.vote(x,head('key',z));
      return [x,12*dy-5];
    });
    const prior=rawPoses.slice();
    if(t===1)prior[0]=anchor.slice();
    // Regularize the measured formation around the recurrent prediction.
    // Distances alone cannot determine the world rotation or reflection.
    const fitted=t===1 ? refine(pairs,prior,t,.99)
      : recoverRangeShape(prior,readRanges(packet.slamDirectRanges,n,.4),2.5);
    let poses=registration?registration.step(fitted,pairs,pooled,t):fitted;
    const mapUpdated=t===snapshots||t%5===0;
    const output=mapUpdated&&seen?map.estimate():null;
    if(output)curves=registration?registration.curves(output):output.curves;
    if(bank){
      const update=bank.step(poses,pairs,t,output?curves:undefined);
      poses=update.poses;
      if(update.curves)curves=update.curves;
    }
    last=t;
    return {t,curveMethod:rightMethod,candidates:[],posePopulation:'all',estimatedPoses:poses,
      curves,mapUpdated,anchorWorld:anchor.slice(),ambiguous:true};
  }};
}
