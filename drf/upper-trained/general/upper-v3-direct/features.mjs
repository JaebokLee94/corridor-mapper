// Current pair ranges (m) -> per-vehicle invariant features. No trajectory or wall parameters.
// H_ij=sqrt(R_ij^2-D_ij^2)/2 approximates sqrt(h_i h_j) near a locally planar reflector.
const mean=x=>x.reduce((a,b)=>a+b,0)/Math.max(x.length,1);
const median=x=>{const s=[...x].sort((a,b)=>a-b),m=s.length>>1;return s.length?(s.length%2?s[m]:(s[m-1]+s[m])/2):0;};
const clip=x=>Math.max(-8,Math.min(8,x));
const dot=(a,b)=>a.reduce((v,x,i)=>v+x*b[i],0);
const scale=(a,s)=>a.map(x=>x*s);
const center=a=>{const m=mean(a);return a.map(x=>x-m);};

// Distance geometry in an arbitrary chart; align its vertical axis using the
// optical height contrasts. Of two mirror images, prefer the previous shape,
// with only a broad observed entrance prior when the first packet arrives.
export function localGeometry(d,h,anchor,last){
 const n=d.length,gram=d.map(row=>row.map(x=>x*x)),row=gram.map(mean),avg=mean(row);
 for(let i=0;i<n;i++)for(let j=0;j<n;j++)gram[i][j]=-.5*(gram[i][j]-row[i]-row[j]+avg);
 const basis=[];
 for(let k=0;k<2;k++){
  let v=center(d[0].map((x,j)=>k?Math.cos(j*2.3):x));
  for(let s=0;s<12;s++){
   let w=gram.map(r=>dot(r,v));for(const u of basis){const f=dot(u,w);w=w.map((x,j)=>x-f*u[j]);}
   const len=Math.sqrt(dot(w,w));if(len<1e-7)break;v=scale(w,1/len);
  }
  basis.push(v);
 }
 const uv=basis.map(v=>{const w=gram.map(r=>dot(r,v));return scale(v,Math.sqrt(Math.max(0,dot(v,w))));});
 const trueH=h.map((z,i)=>z>0?-z:last?.[i]?.[1]??0),target=center(trueH);
 const c=uv.map(v=>dot(v,target)/(.2+dot(v,v)));
 let length=Math.hypot(...c);if(length<.03 && last){for(let i=0;i<2;i++)c[i]=dot(uv[i],center(last.map(x=>x[1])))/(.2+dot(uv[i],uv[i]));length=Math.hypot(...c);}
 const co=length>1e-8?c[0]/length:1,si=length>1e-8?c[1]/length:0;
 const rel=uv[0].map((x,j)=>[(x-uv[0][0])*(-si)+(uv[1][j]-uv[1][0])*co,(x-uv[0][0])*co+(uv[1][j]-uv[1][0])*si]);
 const cost=sign=>rel.reduce((s,p,j)=>{const x=sign*p[0];return s+(last?(x-last[j][0])**2:((anchor[0]+x-3.5)/2.5)**2);},0);
 const sign=cost(1)<=cost(-1)?1:-1;
 return rel.map(([x,y])=>[x*sign,y]);
}
export class DirectFeatures{
 constructor(n,anchor){this.n=n;this.anchor=anchor;this.t=0;}
 step(w){
  const n=this.n,dt=this.t++,d=Array.from({length:n},()=>Array(n).fill(0)),echo=d.map(r=>r.slice()),count=d.map(r=>r.slice()),spread=d.map(r=>r.slice());
  for(const {i,j,dHat} of w.slamDirectRanges??[])if(dHat>=0)d[i-1][j-1]=d[j-1][i-1]=dHat;
  for(const c of w.configs){
   const zs=c.paths.map(p=>p.dHat).filter(v=>v>0&&Number.isFinite(v)),i=c.i-1,j=c.j-1;
   if(zs.length){echo[i][j]=echo[j][i]=Math.min(...zs);count[i][j]=count[j][i]=zs.length;spread[i][j]=spread[j][i]=Math.max(...zs)-echo[i][j];}
  }
  const op=echo.map((r,i)=>r.map((v,j)=>v>0?.5*Math.sqrt(Math.max(0,v*v-d[i][j]**2)):0));
  const h=op.map((r,i)=>{const z=[];for(let j=0;j<n;j++)for(let k=j+1;k<n;k++)if(r[j]>.1&&r[k]>.1&&op[j][k]>.1)z.push(Math.min(80,r[j]*r[k]/op[j][k]));return z.length?median(z):mean(r.filter(v=>v>0));});
  const shape=localGeometry(d,h,this.anchor,this.shape);
  const base=h.map((hh,i)=>{
   const hit=echo[i].filter(v=>v>0),ds=d[i].filter((x,j)=>j!==i);
   return [shape[i][0]/6,shape[i][1]/10,(h[0]-hh)/10,hh/20,h[0]/20,
    d[0][i]/12,mean(ds)/12,Math.max(...ds)/20,Math.min(...ds)/6,echo[0][i]/35,
    mean(hit)/35,(hit.length?Math.min(...hit):0)/35,mean(count[i]),mean(spread[i])/15,
    mean(ds.map(v=>v*v))/200,hit.length/(n-1)];
  });
  this.start??=base;this.prev??=base;this.avg??=base;
  this.avg=base.map((a,i)=>a.map((v,j)=>.86*this.avg[i][j]+.14*v));
  const global=base[0].map((_,j)=>mean(base.map(a=>a[j])));
  const f=base.map((a,i)=>[...a,...this.start[i],...this.avg[i],...global,
    ...a.slice(0,12).map((v,j)=>v-this.prev[i][j]),this.anchor[0]/6,this.anchor[1]/25,+!i,n/10,dt/99,Math.sin(Math.PI*dt/99)].map(clip));
  this.prev=base;this.shape=shape;return {f,d};
 }
}
