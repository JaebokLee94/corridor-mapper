// Reduce near-coincident noisy paths only within the same identified pair at the same instant.
// Keep an actual measured central path; never manufacture a range. Focal positions are carried unchanged.
export function distinctEchoes(wire,multiplier){
  if(!multiplier)return wire;
  let changed=false;
  const configs=wire.configs.map(c=>{
    const rays=c.paths;if(rays.length<2)return c;
    const order=rays.map((q,i)=>i).sort((i,j)=>rays[i].dHat-rays[j].dHat);
    const keep=[];
    for(let a=0;a<order.length;){
      const left=rays[order[a]];let b=a+1;
      while(b<order.length && rays[order[b]].dHat-left.dHat<=multiplier*Math.min(left.sigmaD??0,rays[order[b]].sigmaD??0))b++;
      keep.push(order[(a+b-1)>>1]);a=b;
    }
    if(keep.length===rays.length)return c;
    changed=true;keep.sort((a,b)=>a-b);return {...c,paths:keep.map(i=>rays[i])};
  });return changed?{...wire,configs}:wire;
}
