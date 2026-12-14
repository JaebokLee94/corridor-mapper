// Shortest feasible bistatic path for the horizontal upper-wall approximation.
// Input endpoints (2-D) and paths in m. Output [x, height, cos(incidence)] or
// undefined on a miss. Mirror geometry gives z² = r² - Δx². O(paths) time, O(1) space.
export function contact(a,b,paths){
  const u=b[0]-a[0],v=b[1]-a[1],r0=Math.hypot(u,v);
  let r=Infinity;
  for(const p of paths)if(p.dHat>r0)r=Math.min(r,p.dHat);
  if(!Number.isFinite(r))return;
  const z=Math.sqrt(r*r-u*u);
  return [(a[0]+b[0]+u*v/z)/2,(a[1]+b[1]+z)/2,z/r];
}
