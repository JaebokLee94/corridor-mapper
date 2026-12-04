// Approximate marginals of partial injective assignments, with a unit weight
// for each unmatched predicted path or clutter observation. Likelihood ratios
// absorb Pd/(1-Pd) and the Poisson clutter intensity (per metre).
export function associationBP(weights,iterations=12){
 const m=weights.length,r=weights[0]?.length??0;if(!r)return weights.map(()=>[]);
 let nu=weights.map(row=>row.map(()=>1)),mu=weights.map(row=>row.map(()=>1));
 for(let k=0;k<iterations;k++){
  for(let i=0;i<m;i++){
   const s=1+weights[i].reduce((v,w,j)=>v+w*nu[i][j],0);
   for(let j=0;j<r;j++)mu[i][j]=1/Math.max(1,s-weights[i][j]*nu[i][j]);
  }
  for(let j=0;j<r;j++){
   let s=1;for(let i=0;i<m;i++)s+=weights[i][j]*mu[i][j];
   for(let i=0;i<m;i++)nu[i][j]=1/Math.max(1,s-weights[i][j]*mu[i][j]);
  }
 }
 return weights.map((row,i)=>row.map((w,j)=>{const odds=w*mu[i][j]*nu[i][j];return odds/(1+odds);}));
}
export function measurementRows(predictions,measurements,sd){
 if(!predictions.length||!measurements.length)return [];
 const sorted=predictions.slice().sort((a,b)=>a.hit.d-b.hit.d);
 // Neighboring segments may approximate a single physical specular return.
 const clusters=[];
 for(const p of sorted){
  const group=clusters.at(-1);if(group&&p.hit.d-group[0].hit.d<Math.max(.22,.5*sd))group.push(p);else clusters.push([p]);
 }
 const groups=clusters.filter(set=>measurements.some(r=>Math.abs(set[0].hit.d-r)<4*sd));
 const clutter=Math.max(.03,measurements.length/80),odds=.65/(.35*clutter*Math.sqrt(2*Math.PI)*sd);
 const kernel=(d,r)=>Math.exp(-.5*((d-r)/sd)**2),weights=groups.map(g=>measurements.map(r=>odds*g.reduce((v,p)=>v+kernel(p.hit.d,r),0)/g.length));
 const probabilities=associationBP(weights),rows=[];
 for(let i=0;i<groups.length;i++)for(let k=0;k<measurements.length;k++){
  const mass=probabilities[i][k];if(mass<.015)continue;
  const denom=weights[i][k]*groups[i].length/odds;
  for(const p of groups[i]){const weight=mass*kernel(p.hit.d,measurements[k])/denom;
    if(weight>.005)rows.push({...p,e:p.hit.d-measurements[k],weight});}
 }
 return rows;
}
