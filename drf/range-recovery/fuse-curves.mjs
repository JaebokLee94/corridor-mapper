// Keep the fitted spline as the primary map. Local-profile estimates fill
// gaps where the measured-view CNN and, optionally, the ellipse CNN agree.
function yAt(line,x){
 for(let k=1;k<line.length;k++){
  const a=line[k-1],b=line[k],dx=b[0]-a[0];
  if(dx && (x-a[0])*(x-b[0])<=0)return a[1]+(x-a[0])*(b[1]-a[1])/dx;
 }
 return NaN;
}
export function fillCurves(base,source,check,gate=.9,exclusion=5){
 const out=base.slice();
 for(const curve of source){
  let part=[];
  for(const p of curve){
   const [x,y]=p,near=lines=>Math.min(Infinity,...lines.map(l=>Math.abs(y-yAt(l,x))).filter(Number.isFinite));
   if(near(base)>exclusion && (!check||near(check)<=gate))part.push(p);
   else{if(part.length>2)out.push(part);part=[];}
  }
  if(part.length>2)out.push(part);
 }
 return out;
}
