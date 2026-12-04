// Current-prefix, two-iteration robust bundle adjustment. Input is the sensor
// wire, causal pose proposal [V,2] in metres, and current estimated wall curves.
// State retains 10 poses and two predecessor snapshots for acceleration. Each
// solve uses two sparse weighted least-squares linearizations, 22 Jacobi-PCG
// iterations, and 12 sum-product iterations per bipartite echo association.
import {measurementRows} from './association-bp.mjs';
const copy=x=>x.map(p=>p.slice());
const sub=(a,b)=>[a[0]-b[0],a[1]-b[1]];
const dot=(a,b)=>a[0]*b[0]+a[1]*b[1];
const len=a=>Math.hypot(a[0],a[1]);
function segments(curves){
  const list=[],points=[];
  for(const line of curves){
    const offset=points.length;points.push(...line);
    for(let k=1;k<line.length;k++)list.push({a:line[k-1],b:line[k],ia:offset+k-1,ib:offset+k});
  }
  return {list,points};
}
// The stationary path's derivatives with respect to endpoints and wall control
// heights follow the envelope theorem. Endpoint motion of the contact cancels.
export function specular(a,b,seg){
  const v=sub(seg.b,seg.a),L=len(v);if(L<1e-8)return null;
  const tx=v[0]/L,ty=v[1]/L,n=[-ty,tx],ha=dot(sub(seg.a,a),n),hb=dot(sub(seg.a,b),n);
  if(ha*hb<=0)return null;
  const ua=(a[0]-seg.a[0])*tx+(a[1]-seg.a[1])*ty,ub=(b[0]-seg.a[0])*tx+(b[1]-seg.a[1])*ty;
  const z=(hb*ua+ha*ub)/(ha+hb)/L;
  if(z<0||z>1)return null;
  const s=[seg.a[0]+z*v[0],seg.a[1]+z*v[1]],da=sub(a,s),db=sub(b,s);
  const ra=len(da),rb=len(db);if(!ra||!rb)return null;
  const ga=[da[0]/ra,da[1]/ra],gb=[db[0]/rb,db[1]/rb],gy=-ga[1]-gb[1];
  return {d:ra+rb,z,ga,gb,wa:gy*(1-z),wb:gy*z};
}
function add(rows,idx,jac,residual,sd,robust=false,mass=1){
  const w=mass/(sd*sd*(robust?Math.hypot(1,residual/sd):1));rows.push({idx,jac,residual,w});
}
function cg(rows,n,limit){
  const b=new Float64Array(n),diag=new Float64Array(n).fill(1e-3);
  for(const {idx,jac,residual,w} of rows)for(let i=0;i<idx.length;i++){b[idx[i]]-=w*jac[i]*residual;diag[idx[i]]+=w*jac[i]*jac[i];}
  const d=new Float64Array(n),z=b.map((a,i)=>a/diag[i]),p=z.slice(),r=b.slice(),ap=new Float64Array(n);
  let rz=r.reduce((s,x,i)=>s+x*z[i],0);
  for(let k=0;k<limit&&rz>1e-11;k++){
    for(let i=0;i<n;i++)ap[i]=1e-3*p[i];
    for(const {idx,jac,w} of rows){let u=0;for(let j=0;j<idx.length;j++)u+=jac[j]*p[idx[j]];
      for(let j=0;j<idx.length;j++)ap[idx[j]]+=w*jac[j]*u;}
    const den=p.reduce((s,x,i)=>s+x*ap[i],0);if(den<1e-15)break;
    const alpha=rz/den;for(let i=0;i<n;i++){d[i]+=alpha*p[i];r[i]-=alpha*ap[i];z[i]=r[i]/diag[i];}
    const next=r.reduce((s,x,i)=>s+x*z[i],0);for(let i=0;i<n;i++)p[i]=z[i]+next/rz*p[i];rz=next;
  }
  return d;
}
function optimize(history,curves,options){
  const {window,n,sigma,poseSd,wallSd,accelSd,direct,iterations,clip}=options;
  const start=Math.max(0,history.length-window);
  const frames=history.slice(start),np=2*n,firstWall=np*frames.length;
  const {list,points}=segments(curves),initialY=points.map(p=>p[1]);
  if(!points.length)return;
  for(let it=0;it<iterations;it++){
    const rows=[];
    for(let f=0;f<frames.length;f++){
      const row=frames[f],off=f*np;
      for(let i=0;i<n;i++)for(let d=0;d<2;d++){
        const idx=off+2*i+d,locked=row.t===1&&(!direct||i===0),p=row.poses[i][d];
        add(rows,[idx],[1],p-row.prior[i][d],locked?.0001:poseSd);
        const k=f+start;if(k>=2){
          const a=history[k-1].poses[i][d],b=history[k-2].poses[i][d],ids=[idx],j=[1];
          if(f>0){ids.push(idx-np);j.push(-2);}
          if(f>1){ids.push(idx-2*np);j.push(1);}
          add(rows,ids,j,p-2*a+b,accelSd,true);
        }
      }
      for(const {i,j,d} of row.ranges){
        const v=sub(row.poses[i],row.poses[j]),r=len(v);if(r<1e-8)continue;
        add(rows,[off+2*i,off+2*i+1,off+2*j,off+2*j+1],[v[0]/r,v[1]/r,-v[0]/r,-v[1]/r],r-d,sigma,true);
      }
      for(const {i,j,paths} of row.links){
        if(!paths.length)continue;
        const predictions=[];
        for(const seg of list){const hit=specular(row.poses[i],row.poses[j],seg);if(hit)predictions.push({hit,seg});}
        for(const {hit,seg,e,weight} of measurementRows(predictions,paths,options.assocSd)){
          add(rows,[off+2*i,off+2*i+1,off+2*j,off+2*j+1,firstWall+seg.ia,firstWall+seg.ib],[...hit.ga,...hit.gb,hit.wa,hit.wb],e,sigma,true,weight);}
      }
    }
    for(let k=0;k<points.length;k++)add(rows,[firstWall+k],[1],points[k][1]-initialY[k],wallSd);
    for(const line of curves){
      const k=points.indexOf(line[0]);
      for(let i=1;i<line.length-1;i++)add(rows,[firstWall+k+i-1,firstWall+k+i,firstWall+k+i+1],[1,-2,1],line[i-1][1]-2*line[i][1]+line[i+1][1],Math.max(.3,sigma*1.5),true);
    }
    const delta=cg(rows,firstWall+points.length,22);
    for(let f=0;f<frames.length;f++)for(let i=0;i<n;i++)for(let d=0;d<2;d++){
      if(frames[f].t===1&&(!direct||i===0))continue;
      frames[f].poses[i][d]+=.75*Math.max(-clip,Math.min(clip,delta[f*np+2*i+d]));
    }
    for(let i=0;i<points.length;i++)points[i][1]+=.75*Math.max(-clip,Math.min(clip,delta[firstWall+i]));
  }
}
export class SoftRangeBundle {
  constructor({vehicles,sigmaD=.4,direct=false,finalT,mapStride=8,poseSteps=2,spacing=2}){
    this.options={n:vehicles,sigma:Math.max(.08,sigmaD),direct,finalT,window:10,
      poseSd:.8,wallSd:.6,accelSd:.65,iterations:poseSteps,clip:1,assocSd:1.2,mapStride,segmentSpacing:.75*spacing};
    this.history=[];this.curves=[];this.t=0;
  }
  step(wire,proposal,baseCurves,holdWorld=false){
    const o=this.options,t=wire.t;
    if(t!==this.t+1||!Array.isArray(proposal)||proposal.length!==o.n)throw Error('Invalid causal pose proposal');
    const links=wire.configs.map(({i,j,paths})=>({i:i-1,j:j-1,paths:paths.map(p=>p.dHat).filter(d=>d>0&&Number.isFinite(d)).sort((a,b)=>a-b)}));
    const ranges=o.direct?(wire.slamDirectRanges??[]).map(({i,j,dHat})=>({i:i-1,j:j-1,d:dHat})):[];
    const prior=copy(proposal);
    if(t===1){if(o.direct)prior[0]=wire.slamAnchorStart.slice();else for(let i=0;i<o.n;i++)prior[i]=wire.slamKnownStarts[i].slice();}
    const last=this.history.at(-1),poses=holdWorld ? copy(prior) : prior.map((p,i)=>p.map((v,k)=>v+(last ? .5*(last.poses[i][k]-last.prior[i][k]):0)));
    const frame={t,prior,poses,links,ranges};this.history.push(frame);this.t=t;
    if(this.history.length>12)this.history.shift();
    const update=!holdWorld&&(t===1||t===5||t===o.finalT||(t>5&&(t-5)%o.mapStride===0));
    if(update){
      this.curves=baseCurves.filter(line=>line.length>1).map(line=>{
        const stride=Math.max(1,Math.round(line.length/(1+Math.abs(line.at(-1)[0]-line[0][0])/o.segmentSpacing)));
        return line.filter((_,i)=>i===0||i===line.length-1||i%stride===0).map(p=>p.slice());
      }).filter(c=>c.length>1);
      optimize(this.history,this.curves,o);
    }
    return {t,estimatedPoses:copy(poses),curves:this.curves,candidates:[],mapUpdated:update};
  }
}
