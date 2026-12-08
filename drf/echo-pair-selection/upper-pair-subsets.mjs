// All inputs are measured coordinates and paths at the current tick. Research/training labels are external.
export function enrichChoices(native, wire, history, fleet, previous) {
 const obs=wire.configs.map(({pHat_i:a,pHat_j:b,paths},i)=>{
   const dx=b[0]-a[0],dy=b[1]-a[1],r=paths.reduce((m,p)=>Math.min(m,p.dHat),Infinity);
   const det=r*r-dx*dx-dy*dy,den=2*Math.sqrt(Math.max(1e-6,det+dy*dy));
   const active=Number.isFinite(r)&&det>0;
   return {i,x:(a[0]+b[0])/2+(active?dx*dy/den:0),y:(a[1]+b[1])/2+(active?(det+dy*dy)/den:0),r:active?r:0,active,h:history[i]};
 });
 const live=obs.filter(o=>o.active),pool=live.length?live:obs;
 const center=[0,1].map(j=>pool.reduce((s,o)=>s+(j?o.y:o.x),0)/pool.length);
 const sortedY=pool.map(o=>o.y).sort((a,b)=>a-b),median=sortedY[Math.floor(sortedY.length/2)];
 const proposals=native.map(c=>({...c}));
 if(fleet>=5){
   // Spread the visible tangent footprints, retaining stable pairs that still have usable echoes.
   const available=obs.slice(),rank=[];
   while(rank.length<7&&available.length){
     let best=-Infinity,idx=0;
     for(let k=0;k<available.length;k++){
        const p=available[k],spread=rank.length?Math.min(...rank.map(q=>Math.hypot((q.x-p.x)/7,(q.y-p.y)/4))):0;
        const value=(p.active?2:0)+.48*p.h+Math.min(2.3,spread)-.10*Math.min(8,Math.abs(p.y-median)/4)+.03*Math.min(8,Math.abs(p.x-center[0])/3);
        if(value>best){best=value;idx=k;}
     }
     rank.push(available.splice(idx,1)[0]);
   }
   // New menus inherit neutral existing context; their scored subset descriptors and occupancy are recomputed below.
   const context=native.find(c=>c.names.includes('diverse10'))??native[0];
   for(const k of [4,7]){const pairs=rank.slice(0,k).map(p=>p.i).sort((a,b)=>a-b);if(pairs.length&& !proposals.some(c=>String(c.pairs)===String(pairs)))proposals.push({name:'tangent'+k,features:context.features,pairs});}
 }
 const samples=vals=>{const m=vals.reduce((a,b)=>a+b,0)/Math.max(1,vals.length);return [m,Math.sqrt(vals.reduce((a,b)=>a+(b-m)**2,0)/Math.max(1,vals.length))];};
 return proposals.map(({name,pairs,features})=>{
   const group=pairs.map(i=>obs[i]),g=group.filter(o=>o.active),xs=g.map(o=>o.x),ys=g.map(o=>o.y),rs=g.map(o=>o.r);
   const [x,sdx]=samples(xs),[y,sdy]=samples(ys),[r,sdr]=samples(rs);const n=g.length;
   return {name,pairs,features:[...features,pairs.length/10,n/pairs.length,samples(group.map(o=>o.h))[0],n?(x-center[0])/10:0,n?(y-median)/8:0,sdx/10,sdy/6,r/75,sdr/20,pairs.filter(i=>previous.includes(i)).length/pairs.length,+(name.startsWith('tangent'))]};
 });
}
export function updateHits(wire,old){return wire.configs.map((c,i)=>.82*(old?.[i]??+!!c.paths.length)+.18*+!!c.paths.length);}
