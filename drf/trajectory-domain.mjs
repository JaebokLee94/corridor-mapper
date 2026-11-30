// Horizontal search limits [m] for both measured-prefix estimators. Every Tx/Rx
// position contributes, including when its pair has no echo. O(configs), O(1) space.
export const trajectoryMarginM = 5;
export function extendTrajectoryDomain(previous,configs){
  let lo=previous?.[0]??Infinity,hi=previous?.[1]??-Infinity;
  for(const {pHat_i,pHat_j} of configs){
    lo=Math.min(lo,Math.min(pHat_i[0],pHat_j[0])-trajectoryMarginM);
    hi=Math.max(hi,Math.max(pHat_i[0],pHat_j[0])+trajectoryMarginM);
  }
  return lo<=hi && (lo!==previous?.[0] || hi!==previous?.[1]) ? [lo,hi] : previous;
}
