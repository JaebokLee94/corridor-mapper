// Frozen Adaptive5 scheduler for ten vehicles and one upper wall (x = 0..100 m).
// Float64 inference in JS with exported FP32 weights. No estimator or simulator imports.
import qualityLayers from './weights.mjs';
import motionLayers from './motion.mjs';
import {contact} from './contact.mjs';

const clip=(x,l=0,h=1)=>Math.min(h,Math.max(x,l));
const bin=x=>clip(Math.round(x/2),0,50);
const floats=n=>new Float64Array(n);
const pairs=[],groups=[],vehicles=Array.from({length:10},(_,i)=>i);
for(let i=0;i<10;i++)for(let j=i+1;j<10;j++)pairs.push([i,j]);
// Increasing bit masks preserve the frozen tie break. Edges are in canonical i,j order.
for(let mask=0;mask<1024;mask++){
  const ids=vehicles.filter(i=>mask&(1<<i));
  if(ids.length===5)groups.push({ids,edges:pairs.flatMap(([i,j],k)=>ids.includes(i)&&ids.includes(j)?[k]:[])});
}

// Synchronous scratch space. Read the result before the next call to the same model.
function network(layers){
  const net=layers.map(({w,b})=>({w:Float64Array.from(w.flat()),b,out:floats(b.length)}));
  const final=net.at(-1).out;
  return x=>{
    for(const {w,b,out} of net){
      let k=0;
      for(let j=0;j<b.length;j++){
        let v=b[j];
        for(let i=0;i<x.length;i++)v+=x[i]*w[k++];
        out[j]=out===final?v:Math.max(0,v);
      }
      x=out;
    }
    return x;
  };
}
const quality=network(qualityLayers),motion=network(motionLayers);

/**
 * Input: position/range SD in m. At each t=1,2,... select(t,xy[10][2] in m)
 * returns five zero-based IDs before ranging. Then observe({t,configs}) receives
 * just the ten requested pairs, with one-based i<j and measured echo paths.
 * The training and validation drives contained 100 snapshots.
 * Maximize pair utility plus discounted expected gain subject to <=1 replacement.
 * With P=45 pairs, G=252 groups, K=5 vehicles, B=51 bins and E received paths:
 * O(P * model MACs + G*K² + E) work per tick, O(P+B+G*K²) storage incl. groups.
 */
export function createVehicleSelector({sigmaP,sigmaD}){
  if(![sigmaP,sigmaD].every(s=>Number.isFinite(s)&&s>=0))throw RangeError('Invalid measurement noise');
  // v67 for exact positions, v81 for noisy positions (trained at 0.2 m).
  const noisy=sigmaP>0,continuity=noisy ? .15 : .045;
  const seen=floats(45),hit=floats(45),age=floats(45),last=floats(45);
  const mass=floats(51),height=floats(51),scatter=floats(51);
  const score=floats(45),value=floats(45),bins=floats(45),counts=floats(51);
  const history=[],dY=floats(10);
  let prev,t=0,ready=true;
  function select(time,xy){
    if(!ready||time!==t+1||xy?.length!==10||
        !vehicles.every(i=>xy[i]?.length===2&&Number.isFinite(xy[i][0])&&Number.isFinite(xy[i][1])))
      throw RangeError('Expected consecutive position reports for ten vehicles');
    t++;ready=false;
    const dt=Math.min(4,history.length),lag=history.at(-dt),old=history.at(-1);
    history.push(vehicles.map(i=>[xy[i][0],xy[i][1]]));
    if(history.length>8)history.shift();
    if(!prev){
      prev=vehicles.slice().sort((a,b)=>xy[b][1]-xy[a][1]).slice(0,5);
      return prev.slice();
    }
    // Seven consecutive y increments predict change in position error (m).
    if(noisy&&history.length===8)for(let i=0;i<10;i++){
      const f=[];
      for(let j=1;j<8;j++)f.push((history[j][i][1]-history[j-1][i][1])/.4);
      dY[i]=.2*motion(f)[1];
    }
    for(let k=0;k<45;k++){
      const [i,j]=pairs[k];let a=xy[i],b=xy[j];if(a[0]>b[0])[a,b]=[b,a];
      const mx=(a[0]+b[0])*.5,my=(a[1]+b[1])*.5,u=b[0]-a[0],v=b[1]-a[1];
      const p=quality([(mx-50)/40,my/25,u/25,v/25,Math.abs(v)/25,Math.hypot(u,v)/30,Math.abs(mx)/40,Math.abs(100-mx)/40]);
      const pc=clip(p[3]),b0=bin(mx+15*p[2]),succ=(3*pc+hit[k])/(3+seen[k]);
      // Proxy for expected height-variance reduction, not a spline posterior.
      const P=.36/(1+mass[b0])+.08*scatter[b0]/(1+mass[b0]);
      const R=(sigmaD**2+2*sigmaP**2)/4/Math.max(.12,clip(p[1]));
      const gain=succ*P*P/(P+R)/.36;
      let stability=0;
      if(noisy){
        const dx=mx-(old[i][0]+old[j][0])/2;
        stability=-1.05*clip(Math.abs(dY[i]+dY[j])/(2*Math.max(.2,dx)));
      }else if(dt>1){
        const sy=(my-(lag[i][1]+lag[j][1])/2)/dt;
        stability=-.1*clip(Math.abs(sy)/.2);
      }
      bins[k]=b0;value[k]=.12*gain;
      score[k]=stability+p[0]+.012*my+.1*(succ-pc)+(last[k]===t-1?continuity*(.5+.5*clip(age[k]/4)):0);
    }
    let best=-Infinity,answer;
    for(const {ids,edges} of groups){
      let added=0;
      for(const id of ids)if(!prev.includes(id)&&++added>1)break;
      if(added>1)continue;
      let total=0;
      for(const e of edges)total+=score[e]+value[e]/(1+.5*counts[bins[e]]++);
      for(const e of edges)counts[bins[e]]=0;
      if(total>best){best=total;answer=ids;}
    }
    prev=answer;
    return prev.slice();
  }
  function observe(wire){
    if(ready||wire?.t!==t||wire.configs?.length!==10)throw RangeError('Expected ten scheduled pairs after select');
    // Validate all identities before reading paths. Missing links are not zero-echo reports.
    const keys=new Set();
    for(const {i,j} of wire.configs){
      const k=(i-1)*(20-i)/2+j-i-1;
      if(!Number.isInteger(i)||!Number.isInteger(j)||!(i<j&&prev.includes(i-1)&&prev.includes(j-1))||keys.has(k))
        throw RangeError('Unexpected or duplicate vehicle pair');
      keys.add(k);
    }
    const contacts=wire.configs.map(c=>contact(c.pHat_i,c.pHat_j,c.paths));
    let n=0;
    for(const k of keys){
      const z=contacts[n++],decay=.8**(t-last[k]);
      seen[k]=decay*seen[k]+1;hit[k]=decay*hit[k]+Number(!!z);
      age[k]=z?(last[k]===t-1?age[k]+1:1):0;last[k]=t;
      if(!z||z[0]<-3||z[0]>103)continue;
      const [x,h,cos]=z,center=bin(x);
      for(let b=Math.max(0,center-1);b<=Math.min(50,center+1);b++){
        const weight=cos*cos*(b===center?1:.3);
        const residual=mass[b]?clip(h-height[b],-1,1):0;
        mass[b]+=weight;const a=weight/mass[b];
        height[b]=mass[b]===weight?h:height[b]+a*residual;
        scatter[b]+=a*(residual*residual-scatter[b]);
      }
    }
    ready=true;
  }
  return {select,observe};
}
