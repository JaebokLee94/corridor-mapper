import {EllipseProfile} from './profile.mjs';
const clamp=(x,a,b)=>Math.min(b,Math.max(a,x));
function predict(w,f){
 let h=f.map((x,i)=>clamp((x-w.mu[i])*w.inv[i],-6,6));
 for(let l=0;l<w.layers.length;l++){
  const {w:matrix,b}=w.layers[l];
  h=matrix.map((row,i)=>{
   let z=b[i];for(let j=0;j<row.length;j++)z+=row[j]*h[j];
   return l===w.layers.length-1?z:Math.max(0,z);
  });
 }
 const logits=h.slice(1),peak=logits.indexOf(Math.max(...logits));
 return {reg:clamp(h[0],-14,14),peak:(peak-28)*.5};
}
export function predictRows(profile,weights){
 return profile.map(r=>({...r,...predict(weights,r.f)}));
}
export function buildCurves(rows,{rule,blend}){
 let curves=[],seg=[];
 for(let k=0;k<rows.length;k++){
  const r=rows[k];
  if(!r.valid&&!r.hasNative){if(seg.length>=2)curves.push(seg);seg=[];continue;}
  const correction=rule==='peak'?r.peak:rule==='reg'?r.reg:0;
  const proposed=r.top+correction,alpha=r.valid?(r.hasNative?blend:1):0;
  seg.push([k,r.base+(proposed-r.base)*alpha]);
 }
 if(seg.length>=2)curves.push(seg);
 return curves;
}
export class LearnedProfile {
 constructor(n,weights,policy){this.e=new EllipseProfile(n);this.w=weights;this.policy=policy;}
 observe(wire,poses){this.e.observe(wire,poses);}
 curves(native){const rows=this.e.features(native);return buildCurves(this.w?predictRows(rows,this.w):rows,this.policy);}
}
