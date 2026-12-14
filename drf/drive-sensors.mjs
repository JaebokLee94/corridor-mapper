import {createRng} from './rng.mjs';

// Δt [s], independent Gaussian SDs [m/s, rad/s, rad, m per axis].
export const driveNoise=Object.freeze({dt:.5,speed:.06,yawRate:.002,heading:Math.PI/600,start:.3});
export const usesDrive=method=>method==='drive-slam' || method==='drive-slam-survey';

export function driveStarts(poses,seed){
  return poses.map((p,i)=>{
    if(!i)return p.slice(); // V1 defines the same world origin in both experiments.
    const rng=createRng(seed,'drive-survey',i+1);
    return p.map(v=>v+driveNoise.start*rng.normal());
  });
}

// Truth-side transducer. Consecutive [V,2] points (m) define a straight
// segment ending now. Only the first nonzero segment gets a noisy absolute
// bearing. Subsequent bearings are represented by the nearest body axis
// and signed speed, so reversals need no fictitious π yaw. A stop holds
// the previous axis. These are equivalent controls, not measured chassis
// attitudes. One stream owns headings[V] (rad CCW from +x), O(V) time/space.
export function measureDrive(poses,previous,headings,seed,t){
  if(!Array.isArray(previous)||previous.length<poses.length||!Array.isArray(headings)||
     (t>2 && headings.length!==poses.length))throw new RangeError('Missing drive sensor history');
  const {dt,speed,yawRate,heading}=driveNoise;
  return poses.map(([x,y],i)=>{
    const [a,b]=previous[i],dx=x-a,dy=y-b,d=Math.hypot(dx,dy),old=headings[i];
    if(!Number.isFinite(d))throw new RangeError('Invalid drive displacement');
    const rng=createRng(seed,'drive',t,i+1);
    const reading={speed:speed*rng.normal(),yawRate:yawRate*rng.normal()};
    if(d===0){
      headings[i]=old;
      if(old===undefined)reading.speed=0;
      return reading;
    }
    const direction=Math.atan2(dy,dx);
    let sign=1;
    if(old===undefined){
      headings[i]=direction;
      const angle=direction+heading*rng.normal();
      reading.headingRad=Math.atan2(Math.sin(angle),Math.cos(angle));
    }else{
      let turn=Math.atan2(Math.sin(direction-old),Math.cos(direction-old));
      if(Math.abs(turn)>Math.PI/2){turn-=Math.sign(turn)*Math.PI;sign=-1;}
      headings[i]=old+turn;
      reading.yawRate+=turn/dt;
    }
    reading.speed+=sign*d/dt;
    return reading;
  });
}
