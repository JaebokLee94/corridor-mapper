import policy from './policy.mjs';
import {DirectObserver, LocalWall} from './observer.mjs';
import {fuseWall} from '../ray-readout.mjs';

// The outer router calls this only for the independently generated upper-wall
// motion revision. Unsupported fleets and inconclusive development cells retain
// their existing estimator. This object is owned by one live run.
export async function createIndependentDirect(vehicles, route) {
 const choice=policy[route+'-'+vehicles];if(!choice)return null;
 let pose;
 if (choice.model === 'temporal-gru') {
   const [{DirectGRU}, {default:weights}]=await Promise.all([import('./temporal-gru.mjs'), import('./temporal-weights.mjs')]);
   pose=new DirectGRU(vehicles,weights,choice.alpha);
 } else {
   const {default:weights}=await import('./final-mlp.mjs');
   pose=new DirectObserver(vehicles,weights,choice.policy);
 }
 const wall=choice.wallMix?new LocalWall(vehicles,(await import('./final-wall.mjs')).default):null;
 let previous;
 return {
  step(wire,base){
   // Registration can start late when an initial direct edge is missing.
   if (!previous && wire.t !== 1) return null;
   const corrected=pose.step(wire,base);
   if (pose.disabled) {
     if (!previous) return null;
     previous=base.map(([x,y],i)=>[Math.max(previous[i][0],x),y]);
     return previous;
   }
   previous=corrected;
   wall?.observe(wire,base,pose.current);
   return corrected;
  },
  map(curves){return wall && !pose.disabled?fuseWall(curves,wall.curves(),choice.wallMix):curves;}
 };
}
