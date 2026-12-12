// Input p[N][2] in m, reflected range sets and optional measured i<j
// direct ranges. The body frame is chosen by a proper rigid alignment
// to the previous centred shape. q, theta, c reconstruct p exactly.
// No scene data, target movement, motion sensors or future observations.
const sq=x=>x*x;
const clip=(v,r)=>Math.max(-r,Math.min(r,v));
const mean=a=>a.reduce((s,x)=>s+x,0)/a.length;
function turn([x,y],a) {
  const co=Math.cos(a),si=Math.sin(a);
  return [co*x-si*y,si*x+co*y];
}
function frame(p,last){
  const n=p.length,c=[mean(p.map(a=>a[0])),mean(p.map(a=>a[1]))];
  const u=p.map(([x,y])=>[x-c[0],y-c[1]]);
  let dot=0,cross=0,r=0,xx=0,xy=0;
  for(let i=0;i<n;i++){
    const [x,y]=u[i],[a,b]=last?.u[i]??u[i];
    dot+=a*x+b*y;cross+=a*y-b*x;r+=x*x+y*y;xx+=x*x;xy+=x*y;
  }
  const omega=Math.atan2(cross,dot),theta=(last?.theta??0)+omega;
  return {p,c,u,q:u.map(z=>turn(z,-theta)),theta,omega,radius:Math.max(1,Math.sqrt(r/n)),
    width:Math.sqrt(xx/n),height:Math.sqrt(Math.max(0,r-xx)/n),xy:xy/(r||1)};
}
export function formation(){
  let start;
  const history=[];
  return (p,echoes,ranges)=>{
    const n=p.length;
    const f=frame(p,history.at(-1));start??=f;
    const back=lag=>history.at(-lag)??start;
    const local=Array.from({length:n},()=>[]),delta=Array.from({length:n},()=>[0,0]);
    f.min=[];f.count=[];f.d=[];
    for(let i=0,k=0;i<n;i++)for(let j=i+1;j<n;j++,k++){
      const z=echoes[k].filter(v=>v>0).sort((a,b)=>a-b);
      const r=z[0],num=z.length;
      const dx=p[i][0]-p[j][0],dy=p[i][1]-p[j][1],pred=Math.max(.05,Math.hypot(dx,dy));
      const d=ranges?.[k],res=d>0?d-pred:0;
      // Equal and opposite forces preserve the centroid. Each correction
      // acts along an edge, with zero net first-order torque.
      const gain=clip(res,1.2)/n;
      for(const [a,b] of [[i,1],[j,-1]]){
        delta[a][0]+=gain*dx*b/pred;delta[a][1]+=gain*dy*b/pred;
      }
      f.min.push(r);f.count.push(num);f.d.push(d);
      const v=[num>0?1:0,num,r??0,num>1?z[1]-r:0,num>1?z[num-1]-r:0,
        r?Math.sqrt(Math.max(0,r*r-dx*dx))+p[i][1]+p[j][1]:0,
        res,Math.abs(res),d??pred];
      for(const lag of [1,5,16]){
        const h=back(lag),r0=h.min[k],d0=h.d[k];
        const dr=r0&&r?clip(r-r0,12):0;
        v.push(dr,Math.abs(dr),num-h.count[k],Math.abs(num-h.count[k]),d0&&d?d-d0:0);
      }
      local[i].push(v);local[j].push(v);
    }
    const rows=p.map((pos,i)=>{
      const edges=local[i],v=edges[0].map((_,j)=>mean(edges.map(e=>e[j])));
      const spread=[1,2,5,7,9,14,19].map(j=>Math.sqrt(mean(edges.map(e=>sq(e[j]-v[j])))));
      const a=[Number(!!ranges),n,...f.u[i],...f.q[i],...start.u[i],...delta[i],
        f.c[0]-start.c[0],f.c[1]-start.c[1],f.radius,f.width,f.height,f.xy,
        Math.cos(f.theta),Math.sin(f.theta),f.omega];
      for(const lag of [1,5,16]){
        const b=back(lag);
        a.push(f.c[0]-b.c[0],f.c[1]-b.c[1],f.u[i][0]-b.u[i][0],f.u[i][1]-b.u[i][1],
          f.q[i][0]-b.q[i][0],f.q[i][1]-b.q[i][1],f.theta-b.theta);
      }
      return a.concat(v,spread);
    });
    history.push(f);if(history.length>16)history.shift();
    return {f,rows};
  };
}
// delta c in world coordinates, angular displacement expressed as arc
// length at the current RMS radius, per-vehicle residual in body coordinates.
export function compose({f},z,local,{translation=1,yaw=1,shape=1}={}){
  const a=f.theta+yaw*z[2]/f.radius,n=f.p.length;
  // Project out rigid modes from the proposed deformation.
  const b=local;
  const cx=mean(b.map(p=>p[0])),cy=mean(b.map(p=>p[1]));
  let moment=0,r2=0;
  for(let i=0;i<n;i++){
    const [x,y]=f.q[i];moment+=x*b[i][1]-y*b[i][0];r2+=x*x+y*y;
  }
  const w=moment/Math.max(1e-8,r2);
  return f.q.map(([x,y],i)=>{
    const [xx,yy]=turn([x+shape*(b[i][0]-cx+y*w),y+shape*(b[i][1]-cy-x*w)],a);
    return [xx+f.c[0]+translation*z[0],yy+f.c[1]+translation*z[1]];
  });
}
