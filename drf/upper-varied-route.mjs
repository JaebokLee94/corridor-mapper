import { createRng } from './rng.mjs';
import { evaluateWall } from './wall.mjs';

export const UPPER_VARIED_ROUTE = 'slam-upper-varied';
const lastTime = 99, fleetSize = 10;
const sample = (rng, low, high) => low + (high-low)*rng.uniform();
const clamp = (x, low, high) => Math.min(high, Math.max(low, x));

function waypointTimes(rng, count, low, high) {
  const intervals = Array.from({length:count-1}, () => sample(rng, low, high));
  const total = intervals.reduce((a,b) => a+b, 0), times = [0];
  for (const duration of intervals) times.push(times.at(-1) + lastTime*duration/total);
  times[count-1] = lastTime;
  return times;
}

// Shape-preserving Hermite interpolation with its derivative in metres per snapshot.
function coordinate(times, values) {
  const slopes = values.slice(1).map((v,k) => (v-values[k])/(times[k+1]-times[k]));
  const rates = values.map((_,i) => {
    if (i === 0) return slopes[0];
    if (i === slopes.length) return slopes.at(-1);
    const a = slopes[i-1], b = slopes[i];
    return a*b <= 0 ? 0 : 2*a*b/(a+b);
  });
  return time => {
    let k = 0;
    while (k < times.length-2 && time > times[k+1]) k++;
    const dt = times[k+1]-times[k], u = clamp((time-times[k])/dt, 0, 1), u2 = u*u, u3 = u2*u;
    const a = values[k], b = values[k+1], da = rates[k]*dt, db = rates[k+1]*dt;
    return [
      (2*u3-3*u2+1)*a + (u3-2*u2+u)*da + (-2*u3+3*u2)*b + (u3-u2)*db,
      ((6*u2-6*u)*a + (3*u2-4*u+1)*da + (-6*u2+6*u)*b + (3*u2-2*u)*db)/dt,
    ];
  };
}

/** Truth plant, built once for ten cars, independent of selected fleet/duration and sensor noise.
 * Outputs world positions [V,2] (metres) at zero-based, optionally fractional time, and V1's
 * analytic initial bearing (radians). Clearance uses the physical upper wall. Ordered rejection
 * tests separation at 199 half-frame samples. Work O(attempts*T*V²), temporary storage O(T*V).
 */
export function createUpperVariedRoute(key, wallModel) {
  const rng = createRng(key, 'fleet route');
  const count = 5+Math.floor(rng.uniform()*5), direction = rng.uniform()<.5 ? 1 : -1;
  const times = waypointTimes(rng, count, .45, 1.55);
  const start = sample(rng,7,22), end = sample(rng,78,93), turn = rng.uniform()<.34;
  const peak = turn ? clamp(Math.round(sample(rng,.53,.8)*(count-1)),2,count-2) : count-1;
  const x = waypointTimes(rng, peak+1, .35, 1.6).map(p => start+(end-start)*p/lastTime);
  if (turn) {
    const finish = sample(rng,22,61);
    for (const p of waypointTimes(rng,count-peak,.4,1.6).slice(1)) x.push(end+(finish-end)*p/lastTime);
  }
  const homeY = sample(rng,-11,4), swing = sample(rng,4,12);
  const y = Array.from({length:count}, () => homeY+sample(rng,-swing,swing));
  const paths = [], acceptedTracks = [];
  let headingRad, minVehicleClearance = Infinity;

  for (let v=0; v<fleetSize; v++) {
    for (let attempt=0; attempt<600; attempt++) {
      const individual = createRng(key, 'individual path', v+1, attempt);
      const knots = times.map((t,i) => i===0 || i===count-1 ? t :
        t+sample(individual,-.24,.24)*Math.min(t-times[i-1],times[i+1]-t));
      const xoff = sample(individual,-6,6), yoff = sample(individual,-7,7);
      const longitudinal = coordinate(knots, x.map(a => {
        const xx = clamp(a+xoff+sample(individual,-3.5,3.5),1.5,98.5);
        return direction===1 ? xx : 100-xx;
      }));
      const lateral = coordinate(knots, y.map(a => clamp(a+yoff+sample(individual,-5.5,5.5),-27,15)));
      function pose(time) {
        const [xx,dx] = longitudinal(time), [yy,dy] = lateral(time), wall = evaluateWall(wallModel,xx,1);
        const clipped = yy > wall.value-2;
        const position = [xx,clipped ? wall.value-2 : yy];
        return {position, velocity:[dx,clipped ? wall.first*dx : dy], clearance:wall.value-position[1]};
      }
      const track = Array.from({length:2*lastTime+1}, (_,k) => pose(k*.5));
      if (acceptedTracks.some(other => other.some(([x,y],k) =>
        Math.hypot(x-track[k].position[0], y-track[k].position[1]) < .65))) continue;
      const [dx,dy] = track[0].velocity;
      if (Math.hypot(dx,dy) < .035) continue;
      if (v===0) headingRad = Math.atan2(dy,dx);
      for (const sample of track) minVehicleClearance = Math.min(minVehicleClearance,sample.clearance);
      acceptedTracks.push(track.map(sample => sample.position));
      paths.push(pose);
      break;
    }
    if (paths.length<=v) throw Error('Could not generate a collision-separated fleet for route '+key+' vehicle '+(v+1));
  }
  return {headingRad, minVehicleClearance, posesAt(time, vehicles) {
    if (!Number.isFinite(time) || time<0 || time>lastTime || !Number.isInteger(vehicles) || vehicles<1 || vehicles>fleetSize)
      throw new RangeError('Requested position is outside the upper-wall route');
    return paths.slice(0,vehicles).map(path => path(time).position);
  }};
}
