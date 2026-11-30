// The independent Python & H200 targets predate trajectory bounds. Replay their
// exact spatial inputs after loading all measurements, only for these fixtures.
export function useHistoricalReferenceGrid(spline,grid){
  const [lo,hi]=grid, prepare=spline.prepareGrid.bind(spline);
  spline.prepareGrid=()=>prepare([lo,hi]);
  spline.limits=[lo-5,hi+5];
}
