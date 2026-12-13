import {frame} from '../profile.mjs';
import {rangeSystem} from './ranges.mjs';

// Prefix only. 51 two-metre height corrections, 5 rotation arcs, 5 dx and 5 dy.
// Inputs and outputs use metres, except normalized time/counts. H=J'WJ, b=J'We.
// The additional O(T*N+M^2) summaries are computed before any label access.
export function system(rows,lines,direct){
  const {H,b,T,N,h,votes}=rangeSystem(rows,lines);
  const meta=[Number(direct),Number(N===10),T/100];
  const w=Array.from({length:51},(_,i)=>{
    const y=h[4*i],ok=Number.isFinite(y);
    const d=k=>ok&&Number.isFinite(h[4*i+k])?h[4*i+k]-y:0;
    const v=votes[i*2],mass=v[0]||1;
    return [...meta,i/50,+ok,ok?y:0,d(-2),d(2),d(-8),d(8),d(-20),d(20),
      Math.log1p(v[0]),v[1]/mass,v[2]/mass,v[3]/mass,v[4]/mass,v[9]/mass,
      Math.log1p(H[i*67]),b[i]/(1+H[i*67])];
  });
  const p=Array.from({length:5},(_,i)=>{
    const k=Math.round((i+1)*(T-1)/5),q=rows[k].poses,[x,y,r]=frame(q);
    const j=Math.max(0,k-5),[u,v]=frame(rows[j].poses);
    let a=0,c=0;
    for(const [X,Y] of q){a+=(X-x)**2;c+=(X-x)*(Y-y);}
    const f=[...meta,(i+1)/5,x-k,y,r,(x-u)/(k-j),(y-v)/(k-j),a/(N*r*r),c/(N*r*r)];
    for(const off of [51,56,61]){
      const h=H[(off+i)*67];
      f.push(Math.log1p(h),b[off+i]/(1+h));
    }
    return f;
  });
  return {H,b,w,p};
}
