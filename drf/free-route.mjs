// Truth-side only. Each vehicle has its own sequence of stochastic steering
// and speed commands, with no lane, group pace or prescribed finish time.
// Safety checks may change a command, never the wall. Positions are in m.
// Generate all 120 steps once in vehicle order for prefix-stable cache reuse.
// With V cars, T frames and bounded retries: O(T V²) time and O(T V) storage.
import {createRng} from './rng.mjs';
import {evaluateWall} from './wall.mjs';

const paths=new WeakMap();
const draw=(r,a,b)=>a+(b-a)*r.uniform();
const slopeBound=c=>c.coefficients.slice(1).reduce((s,a,i)=>Math.max(s,Math.abs(a-c.coefficients[i])/c.spacing),0);

function plan(model){
  const {seed,L}=model, variable=model.speedProfile==='variable';
  // The spline derivative is a convex combination of coefficient differences
  // divided by spacing. Each bin's bound covers its entire 0.25 m interval.
  const slope=slopeBound(model.mu)+slopeBound(model.d[1]);
  const roof=Array.from({length:4*L},(_,k)=>evaluateWall(model,(k+.5)/4,1).value-slope/8);
  const fleet=[];
  function safe([x,y],dx,dy,t){
    const X=x+dx,Y=y+dy;
    if(X<.6||X>L-.6||Y< -19.4)return false;
    // Include a 0.6 m body radius in x; preserve >=1 m vertical clearance.
    const hi=Math.min(roof.length-1,Math.floor(4*(Math.max(x,X)+.6)));
    for(let k=Math.max(0,Math.floor(4*(Math.min(x,X)-.6)));k<=hi;k++)
      if(Math.max(y,Y)+1>roof[k])return false;
    for(const track of fleet){
      const [a,b]=track[t-1],[c,d]=track[t];
      // Exact minimum of ||relative position + u*relative velocity|| on [0,1].
      const rx=x-a,ry=y-b,vx=dx-(c-a),vy=dy-(d-b);
      const u=Math.max(0,Math.min(1,-(rx*vx+ry*vy)/(vx*vx+vy*vy||1)));
      if((rx+u*vx)**2+(ry+u*vy)**2<1.2**2)return false;
    }
    return true;
  }
  function trial(id,retry){
    const r=createRng(seed,'free survey steering v1',id,retry);
    // The accepted upper wall is everywhere >=7 m. Starts are independent
    // of its shape and of the requested fleet size, method and sensor noise.
    const start=[draw(r,.65,10),draw(r,-16,3)];
    if(fleet.some(([[x,y]])=>Math.hypot(start[0]-x,start[1]-y)<(id<3?4:1.6)))return;
    const track=[start],bias=draw(r,.35,.85);
    let angle=0,speed=0,remaining=0,desired=0,vx=0,vy=0;
    for(let t=1;t<120;t++){
      if(remaining<=0){
        const pause=t>1&&r.uniform()<.17;
        remaining=Math.floor(pause?draw(r,4,11):draw(r,5,19));
        angle=r.uniform()<bias?draw(r,-1.1,1.1):draw(r,-Math.PI,Math.PI);
        desired=pause?0:variable?draw(r,.15,3.8):draw(r,.85,2.75);
      }
      remaining--;
      angle+=r.normal()*.11;
      speed=desired?Math.max(.1,desired*(1+.08*r.normal())):0;
      const ax=speed*Math.cos(angle)-vx,ay=speed*Math.sin(angle)-vy;
      const gain=Math.min(1,(variable?1.15:.7)/(Math.hypot(ax,ay)||1));
      vx+=gain*ax;vy+=gain*ay;
      const p=track[t-1];
      if(!safe(p,vx,vy,t)){
        // Try evasive turns of increasing magnitude, with either turn
        // direction equally likely. If trapped redraw just this trajectory.
        const a=Math.atan2(vy,vx),side=r.uniform()<.5?-1:1;
        let found=false;
        for(const step of [Math.max(.75,Math.hypot(vx,vy)),.5,1.8,0]){
          for(const turn of [0,.5,-.5,1,-1,1.6,-1.6,2.3,-2.3,Math.PI]){
            angle=a+side*turn;vx=step*Math.cos(angle);vy=step*Math.sin(angle);
            if(safe(p,vx,vy,t)){found=true;break;}
          }
          if(found)break;
        }
        if(!found)return;
        remaining=0;
      }
      track.push([p[0]+vx,p[1]+vy]);
    }
    return track;
  }
  for(let id=0;id<20;id++){
    let track;
    for(let j=0;j<256&&!track;j++)track=trial(id,j);
    if(!track)throw new Error('Could not place a collision-free survey trajectory.');
    fleet.push(track);
  }
  return fleet;
}

// Time is one-based and may be fractional. Return owned pose arrays.
export function freePoses(model,t,vehicles){
  if(!Number.isFinite(t)||t<1||t>120)throw new RangeError('Free route needs time in [1,120].');
  if(!paths.has(model))paths.set(model,plan(model));
  const fleet=paths.get(model),i=Math.floor(t)-1,u=t-1-i;
  return Array.from({length:vehicles},(_,v)=>{
    const a=fleet[v][i];
    if(!u)return a.slice();
    const b=fleet[v][i+1];
    return [a[0]+(b[0]-a[0])*u,a[1]+(b[1]-a[1])*u];
  });
}
