// A caller matching many profiles can supply the fixed measured order and
// scratch space. Only the two current score rows and the traceback are needed.
export function rangeOrder(measured){
  return Array.from(measured,(_,i)=>i).sort((a,b)=>measured[a]-measured[b] || a-b);
}
// Unordered measured[n] and sorted predicted[k] ranges in metres -> matched index pairs.
// Squared and pseudo-Huber costs satisfy the Monge inequality, so an optimum
// is ordered. O(nk) after sorting, O(nk) traceback bytes and O(k) scores.
export function partialRanges(measured, predicted, residualCost, skipBudget, order, work={}) {
  if(!measured.length || !predicted.length)return [];
  // A singleton can improve on skipping at most once. Preserve the DP's
  // strict-positive saving and earliest-sorted-index choice at exact ties.
  if(measured.length===1){
    let best=-1, saving=0;
    for(let j=0;j<predicted.length;j++){
      const next=skipBudget-residualCost(predicted[j]-measured[0]);
      if(next>saving){saving=next;best=j;}
    }
    return best<0?[]:[[0,best]];
  }
  if(predicted.length===1){
    let best=-1, saving=0;
    for(let i=0;i<measured.length;i++){
      const next=skipBudget-residualCost(predicted[0]-measured[i]);
      if(next>saving || (best>=0 && next===saving && measured[i]<measured[best])){
        saving=next;best=i;
      }
    }
    return best<0?[]:[[best,0]];
  }
  const obs=order??rangeOrder(measured);
  const n=obs.length, k=predicted.length, stride=k+1;
  const size=(n+1)*stride;
  if(!work.direction || work.direction.length<size)work.direction=new Uint8Array(size);
  if(!work.a || work.a.length<stride){
    work.a=new Float64Array(stride);
    work.b=new Float64Array(stride);
  }
  const direction=work.direction;
  let prev=work.a,curr=work.b;
  prev.fill(0,0,stride);
  for(let r=1;r<=n;r++) {
    for(let c=1;c<=k;c++) {
      let best=prev[c], action=1;
      if(curr[c-1]>best) { best=curr[c-1]; action=2; }
      const saving=skipBudget-residualCost(predicted[c-1]-measured[obs[r-1]]);
      if(saving>0 && prev[c-1]+saving>best) { best=prev[c-1]+saving; action=3; }
      curr[c]=best; direction[r*stride+c]=action;
    }
    const tmp=prev;prev=curr;curr=tmp;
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
