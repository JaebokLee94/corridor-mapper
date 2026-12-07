// Support point of a bistatic range ellipse under a measured-path normal.
// The wall slope is estimated from previous vehicle poses; three local fits
// alternate surface slope and robust contact-point regression. No wall labels.
const clamp=(x,a,b)=>Math.max(a,Math.min(b,x));
export class NormalMap{
 constructor(kind){this.kind=kind;this.rows=[];this.history=[];}
 observe(q,e){
  const prev=this.history[0]??q;this.history.push(q);if(this.history.length>7)this.history.shift();
  for(let i=0;i<q.length;i++)for(let j=i+1;j<q.length;j++){
   const r=e[i][j];if(!r[4])continue;
   const [ax,ay]=q[i],[bx,by]=q[j],dx=bx-ax,dy=by-ay;
   const vx=ax+bx-prev[i][0]-prev[j][0],vy=ay+by-prev[i][1]-prev[j][1];
   const slope=this.kind==='straight'?0:clamp(vy/Math.max(.5,vx),-1.4,1.4);
   this.rows.push({x:(ax+bx)/2,y:(ay+by)/2,dx,dy,r:r[0],high:r[2],slope});
  }
 }
 curves(){
  const signs=this.kind==='both'?[-1,1]:[this.kind==='lower'?-1:1];
  return signs.flatMap(sign=>{
   let old;const pts=[];
   for(let it=0;it<3;it++){
    pts.length=0;
    for(const l of this.rows){
     const idx=clamp(Math.round(l.x),1,99),prior=old&&old[idx-1]!==null&&old[idx+1]!==null?(old[idx+1]-old[idx-1])/2:l.slope;
     const k=clamp(it?.25*l.slope+.75*prior:l.slope,-1.6,1.6),c=sign/Math.hypot(1,k),nx=-k*c,ny=c;
     const range=l.r,dn=l.dx*nx+l.dy*ny,b2=(range*range-l.dx*l.dx-l.dy*l.dy)/4;
     if(b2<=0)continue;
     const a=Math.sqrt(b2+.25*dn*dn);
     pts.push([l.x+(b2*nx+.25*dn*l.dx)/a,l.y+(b2*ny+.25*dn*l.dy)/a]);
    }
    const bins=Array.from({length:101},()=>[]);
    for(const [x,y] of pts)for(let j=Math.max(0,Math.ceil(x-3));j<=Math.min(100,Math.floor(x+3));j++)bins[j].push([y,Math.exp(-.5*((j-x)/1.25)**2)]);
    old=bins.map(v=>{
     if(v.length<2)return null;v.sort((a,b)=>a[0]-b[0]);const total=v.reduce((s,p)=>s+p[1],0);
     let w=0;for(const p of v){w+=p[1];if(w>=.5*total)return p[0];}return v.at(-1)[0];
    });
   }
   const result=[];let line=[];for(let x=0;x<=100;x++){if(old[x]===null){if(line.length>1)result.push(line);line=[];}else line.push([x,old[x]]);}if(line.length>1)result.push(line);return result;
  });
 }
}
