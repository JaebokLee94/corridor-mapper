// Display and evaluation only. Positions are in the simulator's world axes (metres).
export function slamMapFrame(scenario, t, result, records, joined, side='guarded') {
  if (!t || !scenario) return null;
  const estimated=result?.estimatedPoses??[],reference=scenario.truth?.[t-1]?.p??[];
  const first=scenario.wire?.[0]?.configs?.find(c=>c.i===1 || c.j===1);
  // Older saved runs anchored their reconstruction at the first measured V1 position.
  const anchor=result?.anchorWorld??(first && (first.i===1?first.pHat_i:first.pHat_j));
  const tracks=[],referenceTracks=[];
  const allVehicles=result?.posePopulation==='all' || !!result?.knownStartsWorld?.length;
  let sumSquared=0,validFrames=0;
  for (let k=0;k<t;k++) {
    const poses=(k===t-1?result:records?records[k]?.result:joined?.[k]?.methods?.[side])?.estimatedPoses;
    const truth=scenario.truth?.[k]?.p;
    if(allVehicles && truth?.length>0 && truth.length===reference.length && poses?.length===truth.length){
      for(let i=0;i<poses.length;i++)sumSquared+=(poses[i][0]-truth[i][0])**2+(poses[i][1]-truth[i][1])**2;
      validFrames++;
    }
    scenario.truth?.[k]?.p?.forEach((p,id)=>(referenceTracks[id]??=[]).push(p));
    if (poses) for (let id=0;id<poses.length;id++) (tracks[id]??=[]).push(poses[id]);
  }
  const trajectoryRmseM=validFrames===t?Math.sqrt(sumSquared/(t*reference.length)):null;
  return {t,anchor,allVehicles,trajectoryRmseM,knownStarts:result?.knownStartsWorld,estimated,reference,tracks,referenceTracks,curves:result?.curves??[]};
}

export function slamMapBounds(cameraBounds,domain,overlay,showEstimates,showReference,showCurves,xRange=[-10,domain[1]+10]) {
  const bounds=cameraBounds??domain;
  const result=[...xRange,bounds[2],bounds[3]];
  if (!overlay) return result;
  function includePoint(p) {
    if (!p) return;
    // Leave space for markers and labels; change the auto fit in 10 m increments.
    for(let axis=0;axis<2;axis++){
      const k=2*axis;
      if(p[axis]-2<result[k])result[k]=10*Math.floor((p[axis]-2)/10);
      if(p[axis]+2>result[k+1])result[k+1]=10*Math.ceil((p[axis]+2)/10);
    }
  }
  if(showEstimates){
    (overlay.knownStarts??[overlay.anchor]).forEach(includePoint);
    overlay.estimated.forEach(includePoint);
    overlay.tracks?.forEach(track=>track.forEach(includePoint));
  }
  if(showReference){
    overlay.reference.forEach(includePoint);
    overlay.referenceTracks?.forEach(track=>track.forEach(includePoint));
  }
  if (showCurves) for (const line of overlay.curves) for (const [x,y] of line) {
    if (x<domain[0] || x>domain[1]) continue;
    if(y-1<result[2])result[2]=10*Math.floor((y-1)/10);
    if(y+1>result[3])result[3]=10*Math.ceil((y+1)/10);
  }
  return result;
}
