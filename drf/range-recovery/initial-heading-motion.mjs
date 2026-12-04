// World xy in metres; t is counted in snapshot intervals. One V1 start fix and one
// initial world bearing in radians. Poses are the uncorrected causal Direct output.
// surveyedAnchor is [x,y]; directRanges follows (0,1),(0,2),...,(V-2,V-1).
// A bounded startup only needs the first constellation and direct ranges: O(V²)
// operations per startup step, O(V²) storage, O(V) work after freezing the shift.
export const RANGE_RATE = Object.freeze({
  window:16, gain:0.5, priorSpeed:0.6595110322158987,
  priorScale:0.18491995863866373, maxSpeed:1.049443321220253,
});
export function createRangeRateEstimator(surveyedAnchor, headingRad, sigmaD = .4) {
  if (!Array.isArray(surveyedAnchor) || surveyedAnchor.length !== 2 || !surveyedAnchor.every(Number.isFinite) ||
      !Number.isFinite(headingRad) || !Number.isFinite(sigmaD) || sigmaD < 0) {
    throw TypeError('A finite V1 survey and initial direction are required');
  }
  const {window,gain,priorSpeed,priorScale,maxSpeed}=RANGE_RATE;
  const hx=Math.cos(headingRad), hy=Math.sin(headingRad);
  let t=-1, first=null, ranges0=null, sumGate=0, shift=[0,0], speed=priorSpeed;
  function step(positions,directRanges) {
    t++;
    if(t===0) {
      first=positions.map(p=>p?.slice()??null);ranges0=Array.from(directRanges);
    }
    // Coordinates entering the shift must stay in the original Direct frame.
    if(t<=window && first[0] && positions[0]){
      let sse=0, valid=0, info=1/(priorScale**2), rhs=priorSpeed*info;
      const variance=2*sigmaD**2/Math.max(1,t)**2+priorScale**2;
      for(let i=0,k=0;i<positions.length;i++) for(let j=i+1;j<positions.length;j++,k++){
        const pi=positions[i],pj=positions[j],measured=directRanges[k];
        if(!pi||!pj||!Number.isFinite(measured)||measured<=0)continue;
        const dx=pi[0]-pj[0],dy=pi[1]-pj[1],span=Math.hypot(dx,dy);
        sse+=(span-measured)**2;valid++;
        if(i!==0 || !first[j] || !Number.isFinite(ranges0[k]) || !(ranges0[k]>0) || span<=1e-6)continue;
        const bx=first[0][0]-first[j][0],by=first[0][1]-first[j][1],bspan=Math.hypot(bx,by);
        if(bspan<=1e-6)continue;
        // For true range vectors, the finite-chord identity is exact:
        // d(t)-d(0) = [(r(t)+r(0))/(d(t)+d(0))] dot (delta p1 - delta pj).
        const den=measured+ranges0[k];
        const ux=(dx/span*measured+bx/bspan*ranges0[k])/den;
        const uy=(dy/span*measured+by/bspan*ranges0[k])/den;
        const a=ux*hx+uy*hy;
        const b=(measured-ranges0[k]+ux*(pj[0]-first[j][0])+uy*(pj[1]-first[j][1]))/Math.max(1,t);
        const w=1/(variance*Math.sqrt(1+(a*priorSpeed-b)**2/variance));
        info+=w*a*a;rhs+=w*a*b;
      }
      if (valid) {
        speed=Math.max(0,Math.min(maxSpeed,rhs/info));
        sumGate+=sse>1e-12?Math.max(0,1-(3*sigmaD)**2/(sse/valid)):0;
        const wt=gain*sumGate/(t+1),v1=positions[0];
        shift=[wt*(t*speed*hx-(v1[0]-first[0][0])),wt*(t*speed*hy-(v1[1]-first[0][1]))];
      }
    }
    // An absent position stays absent. The original V1 survey is copied at t=0.
    const positioned=positions.map((p,i)=>!p?null:t===0 && i===0?surveyedAnchor.slice():[p[0]+shift[0],p[1]+shift[1]]);
    return {positions:positioned,shift:shift.slice(),speed};
  }
  return {step};
}
