import {profile} from './profile.mjs';
// One reflection per pair. Cartesians and lengths in m, grid 0..100 at 1 m.
// Condition on the incumbent positions, which may depend on every measurement.
// No wall, seed, ground truth or direct ranges enter the feedback map.
const W=101,vec=()=>new Float64Array(W),sq=x=>x*x;
export function edgesOf(n,configs){
  const out=[];
  for(const {i,j,paths} of configs){
    let d=Infinity;
    for(const {dHat} of paths)if(dHat>0&&dHat<d)d=dHat;
    if(Number.isFinite(d))out.push([Math.min(i,j)-1,Math.max(i,j)-1,d]);
  }
  return out.sort((a,b)=>(a[0]-b[0])*n+a[1]-b[1]);
}
// Select exactly the number of valid pairs that do not touch i. Random
// ranks use only time and target index. Select before testing ellipse validity.
export function select(edges,i,t,mode){
  if(mode==='full')return edges;
  const eligible=edges.filter(([a,b])=>a!==i&&b!==i);
  if(mode!=='random')return eligible;
  let state=(Math.imul(t,0x9e3779b9)^Math.imul(i+1,0x85ebca6b)^0x68bc21eb)>>>0;
  const a=edges.slice();
  for(let j=0;j<eligible.length;j++){
    state=state+0x6d2b79f5|0;
    let z=Math.imul(state^state>>>15,1|state);
    z^=z+Math.imul(z^z>>>7,61|z);
    const k=j+Math.floor(((z^z>>>14)>>>0)/4294967296*(a.length-j));
    [a[j],a[k]]=[a[k],a[j]];
  }
  a.length=eligible.length;
  return a;
}
// Upper root of ||q-pi||+||q-pj||=d at each x. A proxy for a lower
// bound on height only when the measured path is globally shortest.
// O(E*W), with E <= n(n-1)/2. Invalid ellipses are omitted, never resized.
export function ellipses(p,edges){
  return edges.map(([i,j,d])=>{
    const [a,b]=p[i],[u,v]=p[j],dx=u-a,dy=v-b,L=d*d-dy*dy;
    if(!(L>dx*dx))return [i,j,d,1,0,null];
    const cx=(u+a)/2,cy=(v+b)/2,r=.5*Math.sqrt(L);
    const start=Math.max(0,Math.ceil(cx-r)),end=Math.min(W-1,Math.floor(cx+r));
    const slope=dx*dy/L,h=.5*d*Math.sqrt(1-dx*dx/L),z=vec();
    for(let x=start;x<=end;x++)z[x]=cy+slope*(x-cx)+h*Math.sqrt(Math.max(0,1-sq((x-cx)/r)));
    return [i,j,d,start,end,z];
  });
}
// Take the maximum within one snapshot and retain the largest three
// distinct snapshot values. Robust to one arbitrarily high snapshot.
// Neither per-pair density nor missing bins can create a second vote.
export function surface(){
  const best=vec().fill(-Infinity),mid=best.slice(),low=best.slice();
  const count=vec(),sum=vec(),a=best.slice(),time=vec(),h=vec().fill(NaN),spread=vec();
  function add(rows,t){
    a.fill(-Infinity);
    for(const [,,,lo,hi,z] of rows)for(let x=lo;x<=hi;x++)if(z[x]>a[x])a[x]=z[x];
    for(let x=0;x<W;x++){
      const v=a[x];
      if(!Number.isFinite(v))continue;
      count[x]++;sum[x]+=v;
      if(v>best[x]){low[x]=mid[x];mid[x]=best[x];best[x]=v;time[x]=t;}
      else if(v>mid[x]){low[x]=mid[x];mid[x]=v;}
      else if(v>low[x])low[x]=v;
      if(count[x]>=3){h[x]=mid[x];spread[x]=best[x]-low[x];}
    }
  }
  return {h,spread,best,count,sum,time,add};
}
// One normal matrix per target vehicle. Compound the pair derivative
// with the fixed previous map, evaluating only supported interior minima.
export function equations(p,i,edges,map){
  let A=0,B=0,C=0,x=0,y=0,cnt=0,abs=0;
  const h=map.h,[a,b]=p[i],dist=vec();
  for(let k=0;k<W;k++)dist[k]=Math.sqrt(sq(k-a)+sq(h[k]-b));
  for(const [l,r,d] of edges){
    if(l!==i&&r!==i)continue;
    const [u,v]=p[l===i?r:l];
    let j=-1,f=Infinity;
    let q=dist[0]+Math.sqrt(sq(u)+sq(h[0]-v)),z=dist[1]+Math.sqrt(sq(1-u)+sq(h[1]-v));
    for(let k=1;k<W-1;k++){
      const right=dist[k+1]+Math.sqrt(sq(k+1-u)+sq(h[k+1]-v));
      if(z<=q&&z<=right&&z<f){j=k;f=z;}
      q=z;z=right;
    }
    if(j<0||dist[j]<1e-6)continue;
    const e=d-f,gx=(a-j)/dist[j],gy=(b-h[j])/dist[j];
    // Unit-range Jacobian. Include partner and wall uncertainty, and a
    // Cauchy weight for contact switching (0.4 m ranging noise).
    const w=1/(.16+.36+sq(map.spread[j])+.25*e*e);
    A+=w*gx*gx;B+=w*gx*gy;C+=w*gy*gy;x+=w*gx*e;y+=w*gy*e;
    cnt++;abs+=Math.abs(e);
  }
  return [A,B,C,x,y,cnt,abs];
}
// H=[[A,B],[B,C]], b=(x,y). Damped update u=(H+lambda I)^-1 b.
// Weight by R=H(H+lambda I)^-1; isotropic control has equal trace.
// No hard direction cutoff; a null direction has exactly zero gain.
export function step([A,B,C,x,y],iso=false){
  const l=1/.36,d=(A+l)*(C+l)-B*B;
  const u=((C+l)*x-B*y)/d,v=((A+l)*y-B*x)/d;
  const r=1-l*(C+l)/d,s=l*B/d,t=1-l*(A+l)/d;
  return iso?[u*(r+t)/2,v*(r+t)/2]:[r*u+s*v,s*u+t*v];
}
// map(t-1) -> correction(t) -> insert(t), once per emitted packet.
// History is implicit: O(n*W) persistent, O((n+E)*W) scratch, O(n*E*W)
// per snapshot. Keep the evaluation map separate from the feedback maps.
export function receiver(n,mode,average=true){
  const maps=Array.from({length:mode==='full'?1:n},surface),wall=surface();
  let prev,used=0,attempted=0,error=0,selected=0;
  const stats=()=>({used,attempted,error,selected});
  function update(p,edges,t,raw){
    const fits=p.map((_,i)=>equations(p,i,edges,maps[i%maps.length]));
    const q=p.map(([x,y],i)=>{
      const fit=fits[i];
      // The paths incident to one target share its pose and wall.
      // Average their evidence per target, including zero for missing pairs.
      const normal=fit.slice(0,5).map(v=>average?v/(n-1):v);
      const delta=mode==='off'?[0,0]:step(normal,mode==='iso');
      used+=fit[5];error+=fit[6];
      return [prev?Math.max(prev[i][0]+1e-6,x+delta[0]):x,y+delta[1]];
    });
    attempted+=edges.length*2;
    for(let i=0;i<maps.length;i++){
      const set=select(raw,i,t,mode);
      maps[i].add(set,t);
      selected+=set.length*(mode==='full'?n:1);
    }
    wall.add(ellipses(q,edges),t);prev=q;
    return q;
  }
  return {update,maps,wall,stats};
}

// The baseline and auxiliary maps are deliberately separated. Compute motion
// from past observations only. Re-evaluate bistatic ranges at corrected poses
// for every published map. Shape 101 x 48, one row per metre.
export function columns(state,rows,curves,before,direct){
  const {wall:w,maps}=state;
  const a=profile(rows,curves,direct).columns;
  return a.map((v,x)=>{
    const y=v[1],b=before[x],q=w.h[x],ok=Number.isFinite(q);
    let lo=Infinity,hi=-Infinity,s=0,s2=0,count=0;
    for(const m of maps){
      const level=m.h[x];
      if(Number.isFinite(level)){
        count++;s+=level;s2+=level*level;lo=Math.min(lo,level);hi=Math.max(hi,level);
      }
    }
    const mean=count?s/count:0;
    return [...v,Number.isFinite(b)?b-y:0,
      +ok,ok?q-y:0,ok?w.best[x]-q:0,ok?w.spread[x]:0,ok?w.sum[x]/w.count[x]-q:0,
      Math.log1p(w.count[x]),w.time[x]/100,count/maps.length,
      count?mean-y:0,count?hi-lo:0,count?Math.sqrt(Math.max(0,s2/count-mean*mean)):0,
      ok&&count?mean-q:0,ok&&Number.isFinite(w.h[x-1])?q-w.h[x-1]:0,
      ok&&Number.isFinite(w.h[x+1])?w.h[x+1]-q:0];
  });
}
