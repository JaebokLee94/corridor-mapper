// The same measured position estimate enters both the vehicle output and
// EchoSpline. It runs physical map fitting only at scheduled update frames.
export class PhysicalMap{
 constructor(Spline,kind){
  this.fit=new Spline({upper:kind==='upper'||kind==='straight',side:kind==='straight'?'upper':kind,spacing:2});
 }
 observe(poses,wire){
  this.fit.observe({t:wire.t,configs:wire.configs.map(c=>({i:c.i,j:c.j,pHat_i:poses[c.i-1],pHat_j:poses[c.j-1],paths:c.paths}))});
 }
 curves(){return this.fit.estimate().curves;}
}
