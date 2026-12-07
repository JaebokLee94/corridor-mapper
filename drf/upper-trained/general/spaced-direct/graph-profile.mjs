// Canonical neighbour slots preserve which link changed over time. Sort once by
// the surveyed packet's measured optical heights. Later input is prefix-only.
// N×82 node features and N×N ranges (m) -> N×162 node and pair features.
export class GraphProfile{
 constructor(){this.order=null;}
 step(f,d){
  if(!this.order){
   this.order=f.map((_,j)=>j).sort((a,b)=>f[a][3]-f[b][3] || a-b);
   this.initial=d.map(v=>v.slice());
  }
  return f.map((row,i)=>{
   const features=[];
   for(const j of this.order)features.push(d[i][j]/18,this.initial[i][j]/18,
    (d[i][j]-this.initial[i][j])/5,f[j][3],d[0][j]/18,f[j][16],f[j][0],Number(j===0));
   while(features.length<80)features.push(0);
   return [...row,...features.map(v=>Math.min(8,Math.max(-8,v)))];
  });
 }
}
