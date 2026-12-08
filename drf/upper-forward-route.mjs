import {wallEndProgress} from './paper-preset.mjs?v=20261208-independent-motion';
import {createRng} from './rng.mjs';
import {twoLayerWallBounds} from './wall.mjs';

export const UPPER_FORWARD_ROUTE = 'slam-upper-forward';
const tau = 2*Math.PI, lastTime = 99, fleetSize = 10;
const uniform = (rng,lo,hi) => lo+(hi-lo)*rng.uniform();

/** Plant only. Input is a motion seed and the physical upper wall. Output is a continuous
 * world path in metres for each car, and V1's tangent at departure in radians. The
 * longitudinal speed is positive by construction. Two smooth lateral waves vary by scene
 * and vehicle. Random coefficients and future poses never enter a receiver packet.
 * Reject close approaches on a half-snapshot grid. Work O(attempts*T*V²), memory O(T*V).
 */
export function createUpperForwardRoute(key,wallModel) {
  const fleet = createRng(key,'upper forward fleet');
  const wallMinimum=twoLayerWallBounds(wallModel).wallRanges[1][0];
  const centreY = Math.min(uniform(fleet,-6,1),wallMinimum-2-13);
  const centreStart=uniform(fleet,8,15), centreEnd=uniform(fleet,83,91);
  const length=uniform(fleet,63,87), phase=uniform(fleet,0,tau), amplitude=uniform(fleet,1.8,3);
  const paths=[], sampled=[];
  let headingRad, minVehicleClearance=Infinity;
  for(let v=0;v<fleetSize;v++){
    for(let attempt=0;attempt<1000;attempt++){
      const rng=createRng(key,'upper forward vehicle',v,attempt);
      const start=centreStart+uniform(rng,-6,6), end=centreEnd+uniform(rng,-6,6);
      const y0=centreY+uniform(rng,-7.5,7.5);
      const a=amplitude*uniform(rng,.8,1.12), b=uniform(rng,.7,1.65);
      const k=tau/(length*uniform(rng,.92,1.08)), h=tau/uniform(rng,40,73);
      const p=phase+uniform(rng,-.8,.8), q=uniform(rng,0,tau);
      const rate=tau*uniform(rng,.65,1.7), timingPhase=uniform(rng,0,tau), pace=uniform(rng,.09,.24);
      // Integral of 1 + pace*cos(rate*u + phase), normalized to the requested end.
      const progress=u=>u+pace*(Math.sin(rate*u+timingPhase)-Math.sin(timingPhase))/rate;
      const scale=(end-start)/progress(1);
      const at=t=>{
        const x=start+scale*progress(t/lastTime);
        return [x,y0+a*Math.sin(k*x+p)+b*Math.sin(h*x+q)];
      };
      const track=Array.from({length:2*lastTime+1},(_,i)=>at(i/2));
      if(sampled.some(other=>other.some(([x,y],i)=>Math.hypot(x-track[i][0],y-track[i][1])<1.2)))continue;
      sampled.push(track); paths.push(at);
      minVehicleClearance=Math.min(minVehicleClearance,wallMinimum-(y0+a+b));
      if(v===0)headingRad=Math.atan(a*k*Math.cos(k*start+p)+b*h*Math.cos(h*start+q));
      break;
    }
    if(paths.length<=v)throw new Error('Could not generate separated forward routes for this fleet.');
  }
  // A common smooth advance keeps starts, initial heading and inter-vehicle separations intact.
  // The full fleet sets the endpoint so selecting fewer cars cannot change their trajectories.
  const endpoints=sampled.map(track=>track.at(-1)[0]);
  const extraX=wallModel.driveToWallEnd ? wallModel.L-(Math.min(...endpoints)+Math.max(...endpoints))/2 : 0;
  return {headingRad,minVehicleClearance,posesAt(time,vehicles) {
    if(!Number.isFinite(time)||time<0||time>lastTime||!Number.isInteger(vehicles)||vehicles<1||vehicles>fleetSize)
      throw new RangeError('Requested position is outside the forward route.');
    const advance=extraX*wallEndProgress(time);
    return paths.slice(0,vehicles).map(at=>{
      const p=at(time);
      p[0]+=advance;
      return p;
    });
  }};
}
