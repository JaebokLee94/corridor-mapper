// Each scalar bistatic return defines an ellipse. For a proposed local unit
// normal n, its two dual support points q = m +/- Q n / sqrt(n' Q n)
// generate wall-height hypotheses, with Q=((r²-|d|²)I + dd')/4.
// Latent components use a sequential DP-means assignment in the 1-D normal
// coordinate. The resulting geometric estimator has no trained parameters.
export function ellipses(poses,configs,maxLinks=20){
 const out=[];
 const pairs=[...configs].sort((a,b)=>Math.min(a.i,a.j)-Math.min(b.i,b.j)||Math.max(a.i,a.j)-Math.max(b.i,b.j));
 for(let k=0;k<Math.min(maxLinks,pairs.length);k++){
  const {i,j,paths}=pairs[Math.floor((k+.5)*pairs.length/Math.min(maxLinks,pairs.length))];
  const a=poses[Math.min(i,j)-1],b=poses[Math.max(i,j)-1];if(!a||!b)continue;
  const dx=b[0]-a[0],dy=b[1]-a[1],d2=dx*dx+dy*dy;
  for(const {dHat:r} of [...paths].sort((a,b)=>a.dHat-b.dHat)){
   if(!(r>0) || r*r<=d2)continue;
   const s=(r*r-d2)/4;
   out.push([(a[0]+b[0])/2,(a[1]+b[1])/2,s+dx*dx/4,dx*dy/4,s+dy*dy/4]);
  }
 }
 return out;
}
function normalUpdate(x,y,m,frames,o){
 const ny=1/Math.hypot(1,m),nx=-m*ny,prior=x*nx+y*ny;
 const components=[];
 for(const frame of frames){
  const votes=[];
  for(const [mx,my,xx,xy,yy] of frame){
   const qx=xx*nx+xy*ny,qy=xy*nx+yy*ny,h=Math.sqrt(nx*qx+ny*qy);
   if(!(h>0))continue;
   for(const sign of [-1,1]){
    const off=mx*nx+my*ny+sign*h-prior;
    if(Math.abs(off)>o.radius)continue;
    const tx=mx+sign*qx/h,ty=my+sign*qy/h;
    const along=(tx-x)*ny-(ty-y)*nx;
    if(Math.abs(along)>3.5)continue;
    votes.push([off,1-Math.abs(along)/3.5]);
   }
  }
  const sum=votes.reduce((a,v)=>a+v[1],0),den=Math.max(1,sum/2);
  for(const [z,raw] of votes){
   let best=null,min=o.band;
   for(const c of components){const delta=Math.abs(c.mean-z);if(delta<min){min=delta;best=c;}}
   const w=raw/den;
   if(best){best.mass+=w;best.mean+=w*(z-best.mean)/best.mass;}
   else components.push({mean:z,mass:w});
  }
 }
 let best=null,score=0;
 for(const c of components){
  const s=c.mass*Math.exp(-.5*(c.mean/o.prior)**2);
  if(s>score){score=s;best=c;}
 }
 if(score<2||!best)return 0;
 return best.mean/ny*score/(score+o.pseudo);
}
export function clusterMap(curves,frames,o){
 if(!frames.length)return curves;
 return curves.map(line=>{
   if(line.length<2)return line;
   const knots=[];let prev=-Infinity;
   for(let k=0;k<line.length;k++){
     const [x,y]=line[k];if(k<line.length-1&&x-prev<2)continue;
     let l=k,r=k;while(l>0&&x-line[l][0]<1.5)l--;while(r+1<line.length&&line[r][0]-x<1.5)r++;
     const m=(line[r][1]-line[l][1])/(line[r][0]-line[l][0]||1);
     knots.push([x,normalUpdate(x,y,m,frames,o)]);prev=x;
   }
   let j=0;
   return line.map(([x,y])=>{while(j+2<knots.length&&knots[j+1][0]<x)j++;
     const a=knots[j],b=knots[j+1],f=b?(x-a[0])/(b[0]-a[0]||1):0;
     return [x,y+a[1]+f*((b?.[1]??a[1])-a[1])];
   });
 });
}
