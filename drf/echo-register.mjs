import {cell,dense} from './wide-motion.mjs?v=20261214-direct';
import w from './echo-register-weights.mjs?v=20261214-register';

const clip=(v,a,b)=>Math.max(a,Math.min(b,v));
const avg=a=>a.reduce((s,v)=>s+v,0)/a.length;
const head=(name,h)=>dense(h,w[name+'.weight'],w[name+'.bias']);

// One scan, positions [V,2] in metres, measured pairs [i,j,d,...sorted echoes].
// At column x, the upper branch of the shortest echo ellipse gives a wall
// height candidate. Keep just the maximum and its slope, one vote per scan.
// A missing return need not imply free space. Empty columns carry no weight.
function envelope(poses,pairs,step){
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
function accumulate(grid,scan,cx){
  for(const [x,a] of scan.entries())if(a){
    const [y,s]=a,z=clip((y-21)/6,-5,5),d=clip((x-cx)/16,-3,3),u=1/(1+4*s*s);
    for(const k of [0,d>=0?1:2]){
      const m=grid[x][k];
      m[0]+=u;m[1]+=u*z;m[2]+=u*z*z;m[3]+=u*s;m[4]+=u*s*s;
      m[5]+=u*z*s;m[6]+=u*d;m[7]+=u*z*d;
    }
  }
}
function fuse(grid,n,prior){
  const mu=avg(prior);
  const f=grid.map((cells,x)=>{
    const a=(prior[x]-21)/6,h=[a,(prior[x]-mu)/6,(x-50)/50,1/n];
    for(const m of cells){
      const den=Math.max(.01,m[0]),z=m[1]/den,s=m[3]/den,d=m[6]/den;
      h.push(Math.log1p(m[0]/12),z,z-a,Math.sqrt(Math.max(0,m[2]/den-z*z)),
        s,Math.sqrt(Math.max(0,m[4]/den-s*s)),m[5]/den-z*s,d,m[7]/den-z*d);
    }
    return h.map(v=>clip(v,-5,5));
  });
  const left=cell(w,'scanL',1),right=cell(w,'scanR',1);
  const l=f.map(a=>left(a,0).slice()),wall=[];
  for(let x=100;x>=0;x--)wall[x]=prior[x]+6*head('fusion',[...l[x],...right(f[x],0)])[0];
  return wall;
}

// Input: V current positions, sorted link packets, 64 frozen context
// values, current snapshot index. Output: one SE(2)-corrected fleet and
// updated 101-knot map on request. O(EG + H²) work per scan, O(G H²)
// per spatial readout. O(G + 12*26 + H) persistent state for G=101,H=48.
export function echoRegister(n){
  const history=[],rigid=cell(w,'rigid',1);
  const grid=Array.from({length:101},()=>Array.from({length:3},()=>new Float64Array(8)));
  return {
    step(poses,pairs,context,t){
      const cx=avg(poses.map(p=>p[0])),cy=avg(poses.map(p=>p[1]));
      const {features,overlap}=match(envelope(poses,pairs,4),history,cx,cy);
      const spread=(i,c)=>Math.sqrt(avg(poses.map(p=>(p[i]-c)**2)))/12;
      features.push((cx-50)/60,(cy+5)/10,spread(0,cx),spread(1,cy),(t-1)/100,1/n);
      const z=rigid([...context,...features.map(v=>clip(v,-4,4))],0);
      const [x,y,a]=overlap?head('delta',z):[0,0,0];
      const c=Math.cos(.15*a),s=Math.sin(.15*a);
      const next=overlap?poses.map(([u,v])=>[cx+3*x+c*(u-cx)-s*(v-cy),cy+3*y+s*(u-cx)+c*(v-cy)]):poses;
      accumulate(grid,envelope(next,pairs,1),cx+3*x);
      return next;
    },
    curves({wall,curves}){
      const updated=fuse(grid,n,wall);
      return curves.map(line=>line.map(([x])=>[x,updated[x]]));
    }
  };
}
