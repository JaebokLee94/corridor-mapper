// Mapping-only Savitzky–Golay readout, width W and degree two. At update T
// the noncausal local fit for an older timestamp uses only observations <= T.
// Survey coordinates at t=1 remain exact. Online vehicle poses are immutable.
function weights(width, offset, anchored) {
  // Regress on [1,x,x²], or [x,x²] with a fixed intercept at the survey.
  const x=Array.from({length:width},(_,j)=>(j-(anchored?0:offset))/width);
  const design=x.map(v=>anchored?[v,v*v]:[1,v,v*v]);
  const at=anchored?[offset/width,(offset/width)**2]:[1,0,0];
  const gram=at.map((_,i)=>at.map((_,j)=>design.reduce((s,d)=>s+d[i]*d[j],0)));
  const p=at.length,A=gram.map((row,i)=>[...row,at[i]]);
  for(let j=0;j<p;j++){
    let pivot=j;for(let k=j+1;k<p;k++)if(Math.abs(A[k][j])>Math.abs(A[pivot][j]))pivot=k;
    [A[j],A[pivot]]=[A[pivot],A[j]];
    const v=A[j][j];for(let k=j;k<=p;k++)A[j][k]/=v;
    for(let k=0;k<p;k++)if(k!==j){
      const a=A[k][j];for(let l=j;l<=p;l++)A[k][l]-=a*A[j][l];
    }
  }
  const u=A.map(row=>row[p]);const out=design.map(d=>d.reduce((s,v,k)=>s+v*u[k],0));
  if(anchored)out[0]+=1-out.reduce((a,b)=>a+b,0);
  return out;
}

// Fork only the secondary geometric map. Its JS solver and track instances
// carry methods on their prototypes, arrays carry track flags, and observations
// share grid/track references. The stationary-kernel callback is stateless.
function forkMap(value,seen=new Map()){
  if(value===null||typeof value!=='object')return value;
  if(seen.has(value))return seen.get(value);
  if(ArrayBuffer.isView(value)){
    const out=value.slice();seen.set(value,out);return out;
  }
  if(value instanceof Map||value instanceof Set){
    const out=value instanceof Map?new Map():new Set();seen.set(value,out);
    if(value instanceof Map)for(const [k,v] of value)out.set(forkMap(k,seen),forkMap(v,seen));
    else for(const v of value)out.add(forkMap(v,seen));
    return out;
  }
  const out=Array.isArray(value)?new Array(value.length):Object.create(Object.getPrototypeOf(value));
  seen.set(value,out);
  for(const k of Object.keys(value))out[k]=forkMap(value[k],seen);
  return out;
}

export class PrefixWallMap{
  constructor(width,makeMap){
    if(!Number.isInteger(width)||width<3||!(width%2))throw new RangeError('Expected an odd wall smoothing window >=3');
    this.width=width;this.half=(width-1)/2;this.rows=[];this.coefficients=new Map();this.curves=[];
    // All replays consume the same immutable local pose through this closure.
    this.mature=makeMap({step:()=>this.replayPose});
  }
  replay(solver,index,T){
    const width=this.width,first=this.rows[0].wire.t;
    const start=Math.max(1,Math.min(T-width+1,index-this.half)),offset=index-start;
    const id=2*offset+Number(start===1);
    if(!this.coefficients.has(id))this.coefficients.set(id,weights(width,offset,start===1));
    const w=this.coefficients.get(id),row=this.rows[index-first];
    this.replayPose=index===1?row.poses:row.poses.map((_,i)=>[0,1].map(k=>
      w.reduce((s,v,j)=>s+v*this.rows[start-first+j].poses[i][k],0)));
    return solver.step(row.wire);
  }
  // Takes the fresh, allowlisted wire projection owned by JointRangeRecovery
  // and its post-bundle poses. The public result contains separate snapshots.
  step(wire,poses,updated,onlineCurves){
    const t=wire.t;this.rows.push({wire,poses});
    if(t<this.width){this.curves=onlineCurves;return this.curves;}
    if(this.rows.length>this.width)this.rows.shift();
    // The symmetric fit for this prefix is now independent of future samples.
    while(this.mature.t<t-this.half)this.replay(this.mature,this.mature.t+1,t);
    if(updated){
      const tail=forkMap(this.mature);
      let result;
      while(tail.t<t)result=this.replay(tail,tail.t+1,t);
      this.curves=result.curves;
    }
    return this.curves;
  }
}
