// Truth-side only. All routes are drawn once for all 20 vehicles and 120
// frames to keep smaller experiments and cached prefixes identical.
// Work O(T V²) for bounded retries, storage O(T V) plus the wall profile.
import {createRng} from './rng.mjs';
import {evaluateWall} from './wall.mjs';

import {pausedTracks} from './ap-drive.mjs?v=20261213-relay';
import {chooseRelay} from './ap-policy.mjs?v=20261213-relay';

const paths=new WeakMap();
const draw=(r,a,b)=>a+(b-a)*r.uniform();
const slopeBound=c=>c.coefficients.slice(1).reduce((s,a,i)=>Math.max(s,Math.abs(a-c.coefficients[i])/c.spacing),0);

const smooth=u=>u*u*(3-2*u);

// A car draws its own irregular spatial turns and an independent clock.
// Piecewise cubic y(x) has a horizontal tangent at each extremum. Sample
// by arc length so steep bends don't multiply the requested ground speed.
// Input: truth-only RNG and sampled upper wall. Output: 120 [x,y] in m.
function windingTrack(r,L,variable,roof){
  const start=draw(r,.8,9),end=L-draw(r,.8,7);
  const spans=3+Math.floor(4*r.uniform()),first=r.uniform()<.5?-1:1;
  const centre=draw(r,-9,2),amp=draw(r,6,36);
  const widths=Array.from({length:spans},()=>draw(r,.55,1.65));
  const scale=(end-start)/widths.reduce((a,b)=>a+b,0);
  let x=start,y=draw(r,-26,3),length=0;
  const line=[[x,y,0]];
  for(let j=1;j<=spans;j++){
    const X=x+scale*widths[j-1];
    const up=(j%2?first:-first)>0;
    // Wall height limits positive turns only. The generator never moves
    // the wall or uses the route as an observation in the estimator.
    const cap=Math.min(31,...roof.slice(Math.max(0,Math.floor(4*X)-16),Math.ceil(4*X)+17))-1;
    const amplitude=Math.min(amp,up?cap-centre:centre+30);
    const Y=centre+(up?1:-1)*amplitude*draw(r,.48,1);
    const steps=Math.ceil((X-x)*2);
    for(let i=1;i<=steps;i++){
      const u=i/steps,a=x+(X-x)*u,b=y+(Y-y)*smooth(u);
      length+=Math.hypot(a-line.at(-1)[0],b-line.at(-1)[1]);
      line.push([a,b,length]);
    }
    x=X;y=Y;
  }
  const duration=Math.floor(draw(r,99,120)),knots=Math.floor(draw(r,5,12));
  const speeds=Array.from({length:knots+1},()=>variable ? .13+2.65*r.uniform()**2 : draw(r,.5,1.65));
  const pause=r.uniform()<.38?Math.floor(draw(r,13,78)):-20,hold=draw(r,1,6);
  const distance=[0];
  for(let t=0;t<duration;t++){
    const u=knots*t/duration,i=Math.floor(u);
    const pace=speeds[i]+(speeds[i+1]-speeds[i])*smooth(u-i);
    const factor=smooth(Math.min(1,Math.max(0,(Math.abs(t-pause)-hold/2)/4)));
    // Ease into the exit over the final few metres.
    distance.push(distance[t]+pace*factor*smooth(Math.min(1,(duration-t)/20)));
  }
  let k=1;
  return Array.from({length:120},(_,i)=>{
    const d=length*(distance[Math.min(i,duration)]/distance[duration]);
    while(k+1<line.length && line[k][2]<d)k++;
    const [x,y,s]=line[k-1],[X,Y,S]=line[k],u=(d-s)/(S-s);
    return [x+u*(X-x),y+u*(Y-y)];
  });
}

function plan(model){
  const {seed,L}=model, variable=model.speedProfile==='variable';
  // The spline derivative is a convex combination of coefficient differences
  // divided by spacing. Each bin's bound covers its entire 0.25 m interval.
  const slope=slopeBound(model.mu)+slopeBound(model.d[1]);
  const roof=Array.from({length:4*L},(_,k)=>evaluateWall(model,(k+.5)/4,1).value-slope/8);
  const fleet=[];
  // True accepts the segment, false rejects it. A local edit returns null
  // so the caller rechecks the affected segments, including their neighbours.
  function safe([x,y],dx,dy,t,trackToAdjust){
    const X=x+dx,Y=y+dy;
    if(X<.6||X>L-.6||(trackToAdjust?Y< -30||Y>30:Y< -19.4))return false;
    // Include a 0.6 m body radius in x; preserve >=1 m vertical clearance.
    const hi=Math.min(roof.length-1,Math.floor(4*(Math.max(x,X)+.6)));
    for(let k=Math.max(0,Math.floor(4*(Math.min(x,X)-.6)));k<=hi;k++)
      if(Math.max(y,Y)+1>roof[k])return false;
    for(const track of fleet){
      const [a,b]=track[t-1],[c,d]=track[t];
      // Exact minimum of ||relative position + u*relative velocity|| on [0,1].
      const rx=x-a,ry=y-b,vx=dx-(c-a),vy=dy-(d-b);
      const u=Math.max(0,Math.min(1,-(rx*vx+ry*vy)/(vx*vx+vy*vy||1)));
      const px=rx+u*vx,py=ry+u*vy;
      if(px*px+py*py>=1.2**2)continue;
      if(!trackToAdjust)return false;
      // Spread a small separation correction over a few surrounding frames.
      // Recheck every affected segment before accepting the whole track.
      const gap=Math.hypot(px,py),gain=(1.4-gap)/(gap||1);
      for(let k=Math.max(0,t-7);k<=Math.min(119,t+6);k++){
        const w=gain*smooth(Math.max(0,1-Math.abs(k-t+1-u)/6));
        trackToAdjust[k][0]=Math.max(trackToAdjust[k-1]?.[0]??.6,trackToAdjust[k][0]+px*w);
        trackToAdjust[k][1]+=py*w;
      }
      return null;
    }
    return true;
  }
  function winding(id,retry){
    const track=windingTrack(createRng(seed,'wide turns',id,retry),L,variable,roof);
    const [x,y]=track[0];
    if(id<3 && fleet.some(([[a,b]])=>Math.hypot(x-a,y-b)<4))return;
    let corrections=0;
    for(let t=1;t<120;){
      const p=track[t-1],q=track[t];
      if(q[0]<p[0] || Math.hypot(q[0]-p[0],q[1]-p[1])>5)return;
      const ok=safe(p,q[0]-p[0],q[1]-p[1],t,track);
      if(ok)t++;
      else if(ok===false || ++corrections>40)return;
      else t=Math.max(1,t-7);
    }
    if(track[0][0]<.6 || track[0][0]>10 || Math.abs(track[0][1])>30 || track[119][0]<90)return;
    return track;
  }
  // Preserve the random walk for previously recorded scenes.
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
  const generate=model.freeRouteRevision?winding:trial;
  for(let id=0;id<20;id++){
    let track;
    for(let j=0;j<256&&!track;j++)track=generate(id,j);
    if(!track)throw new Error('Could not place a collision-free survey trajectory.');
    fleet.push(track);
  }
  return {fleet,roof};
}

export function apStops(model,t){
  return paths.get(model).schedule[t-1].slice();
}

// Time is one-based and may be fractional. Return owned pose arrays.
export function freePoses(model,t,vehicles){
  if(!Number.isFinite(t)||t<1||t>120)throw new RangeError('Free route needs time in [1,120].');
  if(!paths.has(model))paths.set(model,plan(model));
  const data=paths.get(model);
  if(model.apMode==='mobile'&&!data.mobile){
    const tracks=data.fleet.slice(0,model.vehicles);
    data.schedule=chooseRelay(tracks.map(track=>track[0]));
    data.mobile=pausedTracks(tracks,data.schedule,data.roof);
  }
  const fleet=data.mobile??data.fleet,i=Math.floor(t)-1,u=t-1-i;
  return Array.from({length:vehicles},(_,v)=>{
    const a=fleet[v][i];
    if(!u)return a.slice();
    const b=fleet[v][i+1];
    return [a[0]+(b[0]-a[0])*u,a[1]+(b[1]-a[1])*u];
  });
}
