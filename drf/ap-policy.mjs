import weights from './ap-weights.mjs?v=20261213-relay';

// Only the initial survey [N][2] (m) is observable when planning stops.
// Build alternative relays, each starting with a different group of APs.
// The oldest anchor restarts first, and the remaining cars rotate in order.
// No path, simulator clock profile, seed or true coordinates after t=1.
export function relayOptions(starts){
  const n=starts.length,ids=starts.map((_,i)=>i),small=n===3;
  const order=ids.sort((i,j)=>starts[i][1]-starts[j][1]||starts[i][0]-starts[j][0]);
  const sequences=small?[[0,2,1],[1,0,2],[2,1,0]]:[
    [0,9,4,2,7,1,8,5,3,6],[9,0,6,8,3,7,2,5,1,4],[2,7,5,0,9,4,1,8,3,6]];
  const choices=[];
  for(const indices of sequences){
    const fleet=indices.map(k=>order[k]),[a,b,c]=fleet.map(i=>starts[i]);
    const dist=(p,q)=>Math.hypot(p[0]-q[0],p[1]-q[1])/30;
    const area=Math.abs((a[0]-b[0])*(c[1]-b[1])-(a[1]-b[1])*(c[0]-b[0]))/200;
    for(const [period,count,gap,until=99] of (small?[[6,2,0],[14,2,0],[24,2,0],[12,2,6],[36,2,0],[24,2,0,66]]:[[4,3,0],[9,3,0],[16,3,0],[10,2,0],[10,4,0],[18,4,0]])){
      const features=[n/10,period/24,count/3,gap/6,dist(a,b),dist(b,c),dist(a,c),area,
        ...[a,b,c].flatMap(([x,y])=>[x/10,y/30]),until/99];
      choices.push({fleet,period,count,gap,until,features});
    }
  }
  return choices;
}

// Index 0 is the start survey. A stop at index k freezes motion from k-1 to k.
export function relaySchedule({fleet,period,count,gap,until}){
  return Array.from({length:100},(_,k)=>{
    if(!k||k>until||(k-1)%period>=period-gap)return [];
    const j=Math.floor((k-1)/period);
    return Array.from({length:count},(_,i)=>fleet[(j+i)%fleet.length]);
  });
}

export function chooseRelay(starts){
  const options=relayOptions(starts);
  const score=({features})=>weights.reduce((x,[W,b],k)=>W.map((w,i)=>{
    const z=w.reduce((s,v,j)=>s+v*x[j],b[i]);
    return k===weights.length-1?z:Math.tanh(z);
  }),features)[0];
  return relaySchedule(options.reduce((a,b)=>score(b)>score(a)?b:a));
}
