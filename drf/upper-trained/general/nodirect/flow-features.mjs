// Past and current wall-height proxies at surveyed pair midpoints. Three
// finite candidate speeds summarize how the reflected field changes as the
// convoy crosses it. This is a feature of measured echoes, never a route label.
export function flowFeatures(starts, edges, memory){
 const list=[];const n=starts.length;
 for(let i=0;i<n;i++)for(let j=i+1;j<n;j++){
  const a=starts[i],b=starts[j],[raw,,count]=edges[i][j],r=Math.min(240,raw);
  list.push({i,j,x:(a[0]+b[0])/2,z:.5*Math.sqrt(Math.max(0,r*r-(a[0]-b[0])**2))+(a[1]+b[1])/2,valid:count>0});
 }
 memory.push(list);if(memory.length>16)memory.shift();
 const result=Array.from({length:n},()=>Array(n));
 for(const p of list){
  const f=[];
  for(const lag of [3,8,15]){
   const old=memory[Math.max(0,memory.length-1-lag)];
   for(const speed of [.55,.95,1.45]){
    let mass=0,total=0;
    for(const a of old){if(!a.valid)continue;const w=Math.exp(-.5*((p.x+speed*lag-a.x)/3)**2);
     mass+=w;total+=w*a.z;}
    const good=p.valid&&mass>.25;
    f.push(good?Math.max(-4,Math.min(4,(p.z-total/mass)/4)):0,+good);
   }
  }
  result[p.i][p.j]=result[p.j][p.i]=f;
 }
 return result;
}
