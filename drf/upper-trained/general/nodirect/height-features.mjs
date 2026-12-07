// A locally planar reflector predicts r_ij² − |s_i−s_j|² ≈ 4h_i h_j
// for the first surveyed formation. Current echoes provide a noisy proxy after
// vehicles move. Cyclic triples reject missing rays; no current positions enter.
export function heightFeatures(starts, edges, history) {
  const n = starts.length;
  const z = edges.map((row, i) => row.map(([raw,,count], j) => {
    const r = Math.min(240, raw);
    const d2 = (starts[i][0]-starts[j][0])**2 + (starts[i][1]-starts[j][1])**2;
    return count && r*r>d2 ? .5*Math.sqrt(r*r-d2) : 0;
  }));
  const rows = z.map((row, i) => {
    let sum=0, sum2=0, hits=0, mass=0, covered=0;
    for (let j=0;j<n;j++) if(row[j]>0){
      mass+=row[j]; covered++;
      for (let k=0;k<n;k++) if(row[k]>0 && z[j][k]>0){
        const h=Math.min(90,row[j]*row[k]/Math.max(.01,z[j][k]));
        sum+=h; sum2+=h*h; hits++;
      }
    }
    const mean=mass/Math.max(1,covered), mu=sum/Math.max(1,hits);
    return [hits?mu:mean,mean,Math.sqrt(Math.max(0,sum2/Math.max(1,hits)-mu*mu)+.0001),hits,covered];
  });
  const height=rows.map(r=>r[0]);
  history.first??=height; history.buffer.push(height);
  if(history.buffer.length>17)history.buffer.shift();
  const prior=lag=>history.buffer[Math.max(0,history.buffer.length-1-lag)];
  const five=prior(5),sixteen=prior(16);
  return rows.map(([h,mu,sd,count,covered],i)=>[h/25,mu/25,sd/12,count/(1+count),+(covered>0),
    (h-history.first[i])/10,(h-five[i])/4,(h-sixteen[i])/7,(starts[i][0]-10)/10].map(v=>Math.max(-8,Math.min(8,v))));
}
