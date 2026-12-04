// O(nm) time and memory. Squared and pseudo-Huber costs on sorted 1-D
// ranges satisfy the Monge inequality, so an optimal partial match is ordered.
export function partialRanges(measured, predicted, residualCost, skipBudget) {
  const obs=Array.from(measured,(_,i)=>i).sort((a,b)=>measured[a]-measured[b] || a-b);
  const n=obs.length, k=predicted.length, stride=k+1;
  const direction=new Uint8Array((n+1)*stride);
  let prev=new Float64Array(stride);
  for(let r=1;r<=n;r++) {
    const curr=new Float64Array(stride);
    for(let c=1;c<=k;c++) {
      let best=prev[c], action=1;
      if(curr[c-1]>best) { best=curr[c-1]; action=2; }
      const saving=skipBudget-residualCost(predicted[c-1]-measured[obs[r-1]]);
      if(saving>0 && prev[c-1]+saving>best) { best=prev[c-1]+saving; action=3; }
      curr[c]=best; direction[r*stride+c]=action;
    }
    prev=curr;
  }
  const result=[];
  for(let r=n,c=k;r>0 && c>0;) {
    const action=direction[r*stride+c];
    if(action===3) {result.push([obs[r-1],c-1]); r--; c--;}
    else if(action===2) c--;
    else r--;
  }
  return result.reverse();
}
