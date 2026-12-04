// World-coordinate y(x) support from simultaneous bistatic tangent estimates.
// Each update adds independent, current-frame echo contacts. Preserve surveyed
// evidence at its original support and require corroboration beyond that support.
export class EchoTangentMap {
  constructor(step=.25){this.step=step;this.sides=[new Map(),new Map()];}
  observe(walls,anchor=false){
    const frames=[new Map(),new Map()];
    for(const {n,c,lo,hi} of walls){
      if(Math.abs(n[1])<.3||hi-lo<.15)continue;
      const bins=frames[Number(n[1]>0)],a=n[0]*c+n[1]*lo,b=n[0]*c+n[1]*hi;
      for(let k=Math.ceil(Math.min(a,b)/this.step);k<=Math.floor(Math.max(a,b)/this.step);k++){
        const y=(c-n[0]*k*this.step)/n[1];
        if(!bins.has(k))bins.set(k,[]);
        bins.get(k).push(y);
      }
    }
    for(const [i,rows] of frames.entries())for(const [k,values] of rows){
      let bin=this.sides[i].get(k);
      if(!bin){bin={anchor:null,ys:[]};this.sides[i].set(k,bin);}
      values.sort((a,b)=>a-b);const y=values[values.length>>1];
      if(anchor)bin.anchor=y;else bin.ys.push(y);
    }
  }
  curves(sigma){
    const result=[];
    for(const side of this.sides){
      let line=[],last=-Infinity;
      for(const k of [...side.keys()].sort((a,b)=>a-b)){
        const {anchor,ys}=side.get(k);
        let y=anchor;
        if(y===null && ys.length>=2){
          const sorted=ys.slice().sort((a,b)=>a-b);
          let count=0,selected=0,left=0;
          for(let right=0;right<sorted.length;right++){
            while(sorted[right]-sorted[left]>Math.max(.2,2*sigma))left++;
            const length=right-left+1;
            if(length>count){count=length;selected=left;}
          }
          if(count>=2)y=sorted.slice(selected,selected+count).reduce((a,b)=>a+b,0)/count;
        }
        if(y===null)continue;
        if(k!==last+1||(line.length&&Math.abs(y-line.at(-1)[1])>Math.max(1,3*sigma))){
          if(line.length>=2)result.push(line);line=[];
        }
        line.push([k*this.step,y]);last=k;
      }
      if(line.length>=2)result.push(line);
    }
    return result;
  }
}

// Keep measured tangent support where available. Remaining spline pieces are
// retained only outside its horizontal interval on the same side of the fleet.
export function completeTangentMap(tangents,splines,poses){
  if(!tangents.length)return splines;
  const curves=tangents.slice();
  const meanY=poses.reduce((s,p)=>s+p[1],0)/poses.length;
  for(const line of splines){
    let rest=[];
    for(const p of line){
      const covered=tangents.some(c=>Math.min(c[0][0],c.at(-1)[0])<=p[0]&&p[0]<=Math.max(c[0][0],c.at(-1)[0])&&
        (c[Math.floor(c.length/2)][1]-meanY)*(p[1]-meanY)>=0);
      if(covered){if(rest.length>=2)curves.push(rest);rest=[];}
      else rest.push(p);
    }
    if(rest.length>=2)curves.push(rest);
  }
  return curves;
}
