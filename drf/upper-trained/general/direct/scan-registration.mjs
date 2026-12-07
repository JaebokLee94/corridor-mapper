// Register a proposed fleet translation to an already reported wall. The shortest
// triangulated path is a sampled local specular minimum. Its translation derivative
// is the sum of the unit vectors from that point to the two sensors. No new echo
// is inserted into the map until its own current pose has been finalized.
export function scanShift(poses,edges,curves,scale){
 if(!(scale>0)||!curves?.length)return [0,0];
 const points=curves.filter(curve=>curve.length>=5);if(!points.length)return [0,0];
 const n=poses.length;let shift=[0,0];
 for(let it=0;it<2;it++){
  let xx=1/(scale*scale),yy=xx,xy=0,bx=0,by=0,count=0;
  for(let i=0;i<n;i++)for(let j=i+1;j<n;j++){
   const [observed,,paths]=edges[i][j];if(!paths)continue;
   let best=null,range=Infinity;
   for(const line of points){
    let a=Infinity,mid=Infinity;
    for(let k=0;k<line.length;k++){
     const [x,y]=line[k];const one=Math.hypot(poses[i][0]+shift[0]-x,poses[i][1]+shift[1]-y);
     const two=Math.hypot(poses[j][0]+shift[0]-x,poses[j][1]+shift[1]-y),now=one+two;
     if(k>=2 && mid<=a && mid<=now && mid<range){best=line[k-1];range=mid;}
     a=mid;mid=now;
    }
   }
   if(!best||Math.abs(observed-range)>8)continue;
   let gx=0,gy=0;
   for(const k of [i,j]){const x=poses[k][0]+shift[0]-best[0],y=poses[k][1]+shift[1]-best[1],d=Math.hypot(x,y);
    if(d>.001){gx+=x/d;gy+=y/d;}}
   const res=observed-range,w=1/(1.6**2*Math.hypot(1,res/1.6));
   const rhs=res+gx*shift[0]+gy*shift[1];
   xx+=w*gx*gx;xy+=w*gx*gy;yy+=w*gy*gy;bx+=w*gx*rhs;by+=w*gy*rhs;count++;
  }
  if(!count)return [0,0];const det=xx*yy-xy*xy;
  shift=[(yy*bx-xy*by)/det,(xx*by-xy*bx)/det].map(v=>Math.max(-2,Math.min(2,v)));
 }
 return shift;
}
