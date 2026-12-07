// One conditional posterior per active surface. Mirroring the vertical axis
// lets upper/lower/both share the same orientation and the same fit weights.
export class LayeredMap{
 constructor(Wall,weights,n,direct,kind,anchor){
  this.y=anchor[1];this.kind=kind;
  this.sides=(kind==='both'?[-1,1]:kind==='lower'?[-1]:[1]).map(sign=>{
   const condition=[+direct,+(kind==='both'),+(kind==='straight'),sign,+(n===10),this.y/25];
   const b=weights.enc.b.map((v,i)=>condition.reduce((a,c,j)=>a+c*weights.enc.w[i][34+j],v));
   const model={...weights,enc:{...weights.enc,b}};
   return {sign,wall:new Wall(model,n)};
  });
 }
 observe(positions,e){
  const z=e.map(row=>row.map(r=>[r[0],this.kind==='both'?r[2]:r[1],r[4]]));
  for(const {sign,wall} of this.sides)wall.observe(positions.map(([x,y])=>[x,12+sign*(y-this.y)]),z);
 }
 curves(){return this.sides.flatMap(({wall,sign})=>wall.curves().map(line=>line.map(([x,y])=>[x,this.y+sign*(y-12)])));}
}
