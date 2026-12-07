// Predict whether the entrance spacing can describe current longitudinal
// spread. Inputs are current/past direct ranges and optical summaries only.
const avg=x=>x.reduce((s,v)=>s+v,0)/x.length;
const affine=(x,l)=>l.w.map((w,j)=>w.reduce((s,v,i)=>s+v*x[i],l.b[j]));
export class MotionGate{
 constructor(w){this.w=w;}
 step(d,f){
  this.first??=d.map(row=>row.slice());this.origin??=f.map(r=>r.slice());
  const a=[];for(let i=0;i<d.length;i++)for(let j=i+1;j<d.length;j++)a.push(Math.abs(d[i][j]-this.first[i][j]));
  const measurements=[avg(a),Math.max(...a),Math.sqrt(avg(a.map(v=>v*v))),...[2,3,6,14].map(k=>avg(f.map((r,i)=>Math.abs(r[k]-this.origin[i][k]))))];
  this.maximum=measurements.map((z,k)=>Math.max(this.maximum?.[k]??z,z));
  const x=[...measurements,f[0][80],f[0][81],...this.maximum].map(z=>Math.max(-20,Math.min(20,z)));
  const out=affine(affine(x,this.w[0]).map(v=>Math.max(0,v)),this.w[1])[0];this.probability=1/(1+Math.exp(-out));return this.probability;
 }
}
