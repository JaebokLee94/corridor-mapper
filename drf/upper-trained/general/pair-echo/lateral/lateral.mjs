// The shared upper-wall regression predicts a lateral correction in world metres.
// The feature history uses the causal public pose; longitudinal updates are independent.
import {ScanRegistration} from './scan.mjs';
const clip=(v,a,b)=>Math.max(a,Math.min(b,v));
export class LateralRegistration {
  constructor(n,weights){this.scan=new ScanRegistration(n);this.w=weights;this.heard=false;}
  step(wire,publicPoses,corrected){
    const {features}=this.scan.step(wire,publicPoses),w=this.w;
    this.heard ||= wire.configs.some(c=>c.paths.some(p=>p.dHat>0));
    const ramp=this.heard?Math.min(1,12*(wire.t-1)/99):0;
    return corrected.map(([x,y],i)=>{
      if(ramp===0)return [x,y];
      const f=features[i].map((v,k)=>clip((v-w.mu[k])*w.inv[k],-5,5));
      let d=w.beta[0];
      for(let k=0;k<f.length;k++)d+=f[k]*w.beta[k+1];
      for(let h=0;h<w.b.length;h++){
        let z=w.b[h];
        for(let k=0;k<f.length;k++)z+=f[k]*w.w[k][h];
        d+=Math.cos(z)*w.beta[1+f.length+h];
      }
      return [x,y+ramp*clip(d,-12,12)];
    });
  }
}
