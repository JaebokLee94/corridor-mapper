import {cell,dense} from './wide-motion.mjs?v=20261214-direct';
import w from './echo-register-weights.mjs?v=20261214-recover';

import model from './echo-window-weights.mjs?v=20261214-recover';
import progress from './direct-motion-weights.mjs?v=20261214-direct';

const clip=(v,a,b)=>Math.max(a,Math.min(b,v));
const avg=a=>a.reduce((s,v)=>s+v,0)/a.length;
const head=(name,h)=>dense(h,w[name+'.weight'],w[name+'.bias']);

// One scan, positions [V,2] in metres, measured pairs [i,j,d,...sorted echoes].
// At column x, the upper branch of the shortest echo ellipse gives a wall
// height candidate. Keep just the maximum and its slope, one vote per scan.
// A missing return need not imply free space. Empty columns carry no weight.
export function envelope(poses,pairs,step){
  const cells=Array(100/step+1).fill(null);
  for(const [i,j,,r] of pairs){
    if(!(r>0))continue;
    const [x,y]=poses[i],[X,Y]=poses[j],u=x-X,v=y-Y;
    const b=r*r-v*v,d=b-u*u;
    if(d<=0)continue;
    const cx=(x+X)/2,cy=(y+Y)/2,s=u*v/b,ry=r/2*Math.sqrt(d/b);
    for(let k=0;k<cells.length;k++){
      const z=k*step-cx,q=1-4*z*z/b;
      if(q<=.04)continue;
      const root=Math.sqrt(q),h=cy+s*z+ry*root;
      if(!cells[k]||h>cells[k][0])cells[k]=[h,s-4*ry*z/(b*root)];
    }
  }
  return cells.map(a=>a&&Math.abs(a[1])<1.5?a:null);
}

// Compare overlapping upper envelopes at 3 lags and 3 offsets. For a
// rigid displacement the first-order change at fixed x is
// dy - slope*dx + angle*((x-cx)+slope*(height-cy)). The corresponding
// residual moments are features of a causal recurrent registration filter.
function match(scan,history,cx,cy){
  const features=[0,0,0,0,0];
  for(const [k,a] of scan.entries())if(a){
    const [y,s]=a,z=(4*k-cx)/20;
    features[0]++;features[1]+=(y-21)/6;features[2]+=s;features[3]+=z;features[4]+=z*s;
  }
  for(let j=1;j<5;j++)features[j]/=Math.max(1,features[0]);
  features[0]/=scan.length;
  let overlap=false;
  for(const lag of [1,4,12])for(const shift of [-1,0,1]){
    const past=history.at(-lag);
    let mass=0,e=0,abs=0,dx=0,rot=0,slope=0;
    if(past)for(const [k,a] of scan.entries()){
      const b=past[k+shift];
      if(!a||!b)continue;
      const [y,s]=a,[h,g]=b,r=clip((h-y)/3,-3,3),u=1/(1+4*(g-s)**2);
      mass+=u;e+=u*r;abs+=u*Math.abs(r);dx+=u*r*g;
      rot+=u*r*(4*k-cx+g*(y-cy))/20;slope+=u*(g-s);
    }
    const den=Math.max(1,mass);
    if(mass>0)overlap=true;
    features.push(mass/scan.length,e/den,abs/den,dx/den,rot/den,slope/den);
  }
  history.push(scan);
  if(history.length>12)history.shift();
  return {features,overlap};
}

// Weighted sufficient statistics for all scans and for approaches from
// either side of a knot. Fixed memory, no later packet can change a pose.
export function accumulate(grid,scan,cx){
  for(const [x,a] of scan.entries())if(a){
    const [y,s]=a,z=clip((y-21)/6,-5,5),d=clip((x-cx)/16,-3,3),u=1/(1+4*s*s);
    for(const k of [0,d>=0?1:2]){
      const m=grid[x][k];
      m[0]+=u;m[1]+=u*z;m[2]+=u*z*z;m[3]+=u*s;m[4]+=u*s*s;
      m[5]+=u*z*s;m[6]+=u*d;m[7]+=u*z*d;
    }
  }
}
export function mapFeatures(grid,n,prior){
  const mu=avg(prior);
  return grid.map((cells,x)=>{
    const a=(prior[x]-21)/6,h=[a,(prior[x]-mu)/6,(x-50)/50,1/n];
    for(const m of cells.slice(0,3)){
      const den=Math.max(.01,m[0]),z=m[1]/den,s=m[3]/den,d=m[6]/den;
      h.push(Math.log1p(m[0]/12),z,z-a,Math.sqrt(Math.max(0,m[2]/den-z*z)),
        s,Math.sqrt(Math.max(0,m[4]/den-s*s)),m[5]/den-z*s,d,m[7]/den-z*d);
    }
    return h.map(v=>clip(v,-5,5));
  });
}
function fuse(grid,n,prior){
  const f=mapFeatures(grid,n,prior);
  const left=cell(w,'scanL',1),right=cell(w,'scanR',1);
  const l=f.map(a=>left(a,0).slice()),wall=[];
  for(let x=100;x>=0;x--)wall[x]=prior[x]+6*head('fusion',[...l[x],...right(f[x],0)])[0];
  return wall;
}

// q = [dx/1.5, dy/0.7, yaw/0.035] is a rigid increment about the centroid.
// For a measured profile y(x), dy(x) = -s*dx + dy + (x-cx+s*(y-cy))*yaw.
// Minimize sum w*(h+Jq-H)^2 + 6*||q-prior||² over W poses and G heights.
// Each iteration updates robust weights, eliminates the common heights H
// by weighted means, then takes a trace-bounded gradient step per pose.
// Input recent frames [W<=16], inferred poses in metres. No measurement
// after this call can change the positions already sent to the simulator.
function adjust(frames){
  const reverse=cell(model,'recent',1);
  for(let i=frames.length-1;i>=0;i--){
    const f=frames[i],h=reverse(f.state,0);
    f.prior=dense([...f.state,...h],model['offset.weight'],model['offset.bias']);
    f.q=f.fixed?[0,0,0]:f.prior.slice();
  }
  for(let iter=0;iter<3;iter++){
    const sum=new Float64Array(26),mass=new Float64Array(26);
    for(const {terms,q} of frames)for(const a of terms){
      a.height=a.y+a.jx*q[0]+.7*q[1]+a.ja*q[2];
      sum[a.k]+=a.w*a.height;mass[a.k]+=a.w;
    }
    const weighted=new Float64Array(26),weights=new Float64Array(26);
    for(const {terms} of frames)for(const a of terms){
      const r=a.height-sum[a.k]/Math.max(.001,mass[a.k]);
      a.robust=a.w/(1+(r/1.5)**2);
      weighted[a.k]+=a.robust*a.height;weights[a.k]+=a.robust;
    }
    for(const {terms,q,prior,fixed} of frames){
      if(fixed)continue;
      let den=6,gx=0,gy=0,ga=0;
      for(const {height,k,jx,ja,robust} of terms){
        const r=robust*(height-weighted[k]/Math.max(.00001,weights[k]));
        gx+=r*jx;gy+=r*.7;ga+=r*ja;
        den+=robust*(jx*jx+.49+ja*ja);
      }
      q[0]-=(gx+6*(q[0]-prior[0]))/den;
      q[1]-=(gy+6*(q[1]-prior[1]))/den;
      q[2]-=(ga+6*(q[2]-prior[2]))/den;
    }
  }
  for(const f of frames){
    const {poses,cx,cy,q}=f,c=Math.cos(.035*q[2]),s=Math.sin(.035*q[2]);
    f.aligned=f.fixed?poses:poses.map(([x,y])=>[
      cx+1.5*q[0]+c*(x-cx)-s*(y-cy),cy+.7*q[1]+s*(x-cx)+c*(y-cy)]);
  }
}

// Committed scans leave the window exactly once. The active suffix is
// reprojected into a scratch grid at each readout. No stale votes survive.
// Cost per packet O(W*(G+H²)), plus O(W*G*(E+H)+G*H²) per readout;
// bounded state O(G*H+W*(E+G+H)), G=101, H=64, E=N(N-1)/2.
function rollingMap(n){
  const past=cell(model,'past',1),frames=[];
  const committed=Array.from({length:101},()=>[new Float64Array(8),new Float64Array(8),
    new Float64Array(8),new Float64Array(129)]);
  function insert(grid,f){
    const p=f.aligned,cx=avg(p.map(a=>a[0])),scan=envelope(p,f.pairs,1);
    accumulate(grid,scan,cx);
    for(const [x,a] of scan.entries())if(a){
      const s=a[1],mass=1/(1+6*s*s)**2,m=grid[x][3],d=(x-cx)/14;
      m[128]+=mass;
      for(let j=0;j<64;j++){
        const v=mass*f.state[j];
        m[j]+=v;m[64+j]+=v*d;
      }
    }
  }
  return {
    step(poses,pairs,features,t){
      if(frames.length===16)insert(committed,frames.shift());
      const cx=avg(poses.map(p=>p[0])),cy=avg(poses.map(p=>p[1]));
      const prev=frames.at(-1),x=poses.map(p=>p[0]-cx),y=poses.map(p=>p[1]-cy);
      const motion=j=>avg(poses.map((p,i)=>Math.abs(p[j]-prev.poses[i][j])))/2;
      const a=[(cx-progress.mx[n][t-1])/6,(cy+5)/10,prev?(cx-prev.cx)/2:0,prev?(cy-prev.cy)/2:0,
        avg(x.map((z,i)=>z*y[i]))/80,avg(x.map(Math.abs))/10,avg(y.map(Math.abs))/10,
        Math.max(...x)/15,Math.min(...x)/15,Math.max(...y)/15,Math.min(...y)/15,
        prev?motion(0):0,prev?motion(1):0];
      const scan=envelope(poses,pairs,4),terms=[];
      for(const [k,b] of scan.entries())if(b){
        const [h,s]=b;
        terms.push({k,y:h,jx:-1.5*s,ja:.035*(4*k-cx+s*(h-cy)),w:1/(1+6*s*s)});
      }
      a.push(...scan.map(b=>+!!b),...scan.map(b=>b?(b[0]-21)/6:0),...scan.map(b=>b?b[1]:0));
      const state=past([...features,...a.map(v=>clip(v,-4,4))],0).slice();
      frames.push({poses,pairs,cx,cy,terms,state,fixed:t===1||!terms.length});
      adjust(frames);
      return frames.at(-1).aligned;
    },
    estimate(wall){
      const grid=committed.map(row=>row.map(a=>a.slice()));
      for(const f of frames)insert(grid,f);
      const prior=fuse(grid,n,wall);
      const x=mapFeatures(grid,n,prior);
      for(const [k,row] of grid.entries()){
        const m=row[3],d=Math.max(.01,m[128]);
        for(let j=0;j<128;j++)x[k].push(clip(m[j]/d,-5,5));
      }
      const left=cell(model,'left',1),right=cell(model,'right',1);
      const h=x.map(a=>left(a,0).slice());
      for(let k=100;k>=0;k--)prior[k]+=3*dense([...h[k],...right(x[k],0)],
        model['readout.weight'],model['readout.bias'])[0];
      return prior;
    }
  };
}

// Input: V current positions, sorted link packets, 64 frozen context
// values, current snapshot index. Output: one SE(2)-corrected fleet and
// updated 101-knot map on request. O(EG + H²) work per scan, O(G H²)
// per spatial readout. O(G + 12*26 + H) persistent state for G=101,H=48.
export function echoRegister(n,windowed=false){
  const recent=windowed?rollingMap(n):null;
  const history=[],rigid=cell(w,'rigid',1);
  const grid=Array.from({length:101},()=>Array.from({length:3},()=>new Float64Array(8)));
  return {
    step(poses,pairs,context,t){
      const cx=avg(poses.map(p=>p[0])),cy=avg(poses.map(p=>p[1]));
      const {features,overlap}=match(envelope(poses,pairs,4),history,cx,cy);
      const spread=(i,c)=>Math.sqrt(avg(poses.map(p=>(p[i]-c)**2)))/12;
      features.push((cx-50)/60,(cy+5)/10,spread(0,cx),spread(1,cy),(t-1)/100,1/n);
      const input=[...context,...features.map(v=>clip(v,-4,4))];
      const z=rigid(input,0);
      const [x,y,a]=overlap?head('delta',z):[0,0,0];
      const c=Math.cos(.15*a),s=Math.sin(.15*a);
      const next=overlap?poses.map(([u,v])=>[cx+3*x+c*(u-cx)-s*(v-cy),cy+3*y+s*(u-cx)+c*(v-cy)]):poses;
      if(recent)return recent.step(next,pairs,input,t);
      accumulate(grid,envelope(next,pairs,1),cx+3*x);
      return next;
    },
    curves({wall,curves}){
      const updated=recent?recent.estimate(wall):fuse(grid,n,wall);
      return curves.map(line=>line.map(([x])=>[x,updated[x]]));
    }
  };
}
