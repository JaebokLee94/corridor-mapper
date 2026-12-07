// Incident pair range changes across four causal intervals (metres per frame).
// Project direct-range rates onto the measured range shape to estimate relative
// motion, and separately pool the bistatic path changes and normal heights. No
// physical velocity, position after the first survey, or future output enters.
import {DirectFeatures as Base} from '../../direct/features.mjs';
const average=v=>v.length?v.reduce((a,b)=>a+b,0)/v.length:0;
const safe=(x,r=8)=>Math.max(-r,Math.min(r,x));
function moments(z) {
  if(!z.length)return [0,0,0];
  const mu=average(z),sd=Math.sqrt(average(z.map(v=>(v-mu)**2)));
  return [mu,sd,z.slice().sort((a,b)=>a-b)[Math.floor(z.length/2)]];
}
export class DirectFeatures extends Base {
  constructor(n,anchor,h){super(n,anchor,h);this.bank=[];}
  step(wire) {
    const {x,q}=super.step(wire),n=this.n;
    const z=Array.from({length:n},()=>Array(n)),d=Array.from({length:n},()=>Array(n));
    for(const {i,j,paths} of wire.configs){
      const s=paths.map(p=>p.dHat).filter(p=>p>0&&Number.isFinite(p));z[i-1][j-1]=z[j-1][i-1]=s.length?Math.min(...s):0;
    }
    for(const {i,j,dHat} of wire.slamDirectRanges)if(dHat>0)d[i-1][j-1]=d[j-1][i-1]=dHat;
    const row={d,z,q};this.bank.push(row);if(this.bank.length>25)this.bank.shift();
    const out=x.map((o,i)=>{
      const phys=[];
      for(const lag of [1,4,12,24]){
        const l=Math.min(lag,this.bank.length-1),old=this.bank[this.bank.length-1-l];
        let xx=.05,xy=0,yy=.05,xr=0,yr=0,xd=0,yd=0;const dd=[],dr=[],dn=[];
        if(l>0)for(let j=0;j<n;j++){
          const a=d[i][j],b=old.d[i][j];if(!(a>0&&b>0))continue;
          const u=q[i][0]-q[j][0],v=q[i][1]-q[j][1],norm=Math.hypot(u,v);if(norm<1e-8)continue;
          const ex=u/norm,ey=v/norm,r=safe((a-b)/l,4);dd.push(r);
          xx+=ex*ex;xy+=ex*ey;yy+=ey*ey;xd+=ex*r;yd+=ey*r;
          const c=z[i][j],f=old.z[i][j];if(!(c>0&&f>0))continue;
          const s=safe((c-f)/l,5);dr.push(s);xr+=ex*s;yr+=ey*s;
          if(c>a&&f>b)dn.push(safe(.5*(Math.sqrt(c*c-a*a)-Math.sqrt(f*f-b*b))/l,5));
        }
        const det=xx*yy-xy*xy;
        phys.push(...moments(dd),...moments(dr),...moments(dn),safe((yy*xd-xy*yd)/det),safe((xx*yd-xy*xd)/det),
          safe((yy*xr-xy*yr)/det),safe((xx*yr-xy*xr)/det),dd.length/(n-1),dr.length/(n-1));
      }
      return o.concat(phys);
    });return {x:out,q};
  }
}
