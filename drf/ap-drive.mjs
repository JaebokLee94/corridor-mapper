// Truth-side only. Minimum of ||r + u v||² for simultaneous motion, 0 <= u <= 1.
function conflict(a,b,c,d){
  const x=a[0]-c[0],y=a[1]-c[1],vx=b[0]-d[0]-x,vy=b[1]-d[1]-y;
  const u=Math.max(0,Math.min(1,-(x*vx+y*vy)/(vx*vx+vy*vy||1)));
  return (x+u*vx)**2+(y+u*vy)**2<1.2**2;
}

// The same conservative upper-wall envelope as free-route, at 0.25 m per bin.
function inside([x,y],[X,Y],roof){
  if(X<x||X>roof.length/4-.6||Math.abs(Y)>30)return false;
  const last=Math.min(roof.length-1,Math.floor(4*(X+.6)));
  for(let k=Math.max(0,Math.floor(4*(x-.6)));k<=last;k++)
    if(Math.max(y,Y)+1>roof[k])return false;
  return true;
}

// Validated tracks [N][T][2] in m -> delayed tracks of identical shape.
// schedule[t] contains zero-based vehicles held from t-1 to t (t=0 is the survey).
// Holds and safety waits freeze each car's own clock. No catch-up speed.
// O(T N³) worst case for cascaded yields, O(T N) output, O(N) working space.
export function pausedTracks(tracks,schedule,roof){
  const n=tracks.length,clock=Array(n).fill(0),wait=Array(n).fill(0);
  const out=tracks.map(track=>[track[0].slice()]);
  for(let t=1;t<tracks[0].length;t++){
    const p=out.map(track=>track[t-1]),speed=[],angle=[];
    function steer(i,offset){
      const [x,y]=p[i],a=angle[i]+offset,s=speed[i];
      const q=[x+s*Math.cos(a),y+s*Math.sin(a)];
      return inside(p[i],q,roof)?q:null;
    }
    const q=tracks.map((track,i)=>{
      if(schedule[t]?.includes(i))return p[i];
      const a=track[clock[i]],b=track[clock[i]+1],[x,y]=p[i];
      const budget=Math.hypot(b[0]-a[0],b[1]-a[1]);
      const dist=Math.hypot(b[0]-x,b[1]-y);
      speed[i]=Math.min(budget,dist);
      angle[i]=Math.atan2(b[1]-y,b[0]-x);
      if(dist<=budget && inside(p[i],b,roof))return b;
      return steer(i,0)??p[i];
    });
    // Yield one car where possible. A new wait can block a third car,
    // so recheck until stable. Each conflict cancels at least one move.
    let changed;
    do{
      changed=false;
      for(let i=0;i<n;i++)for(let j=0;j<i;j++){
        if(!conflict(p[i],q[i],p[j],q[j]))continue;
        if(q[i]===p[i] && q[j]===p[j])throw new RangeError('Overlapping vehicle starts.');
        if(!conflict(p[i],p[i],p[j],q[j]))q[i]=p[i];
        else if(!conflict(p[i],q[i],p[j],p[j]))q[j]=p[j];
        else {q[i]=p[i];q[j]=p[j];}
        changed=true;
      }
    }while(changed);
    for(let i=0;i<n;i++){
      // A head-on encounter can otherwise leave both cars waiting forever.
      // Spend at most the original step length and check all committed moves.
      if(q[i]===p[i] && speed[i]>0 && ++wait[i]>=2){
        for(const offset of [0,.35,-.35,.7,-.7,1.1,-1.1,1.6,-1.6,2,-2]){
          const b=steer(i,offset);
          if(b && !q.some((d,j)=>j!==i&&conflict(p[i],b,p[j],d))){q[i]=b;break;}
        }
      }
      if(q[i]!==p[i]){clock[i]++;wait[i]=0;}
      out[i].push(q[i].slice());
    }
  }
  return out;
}
