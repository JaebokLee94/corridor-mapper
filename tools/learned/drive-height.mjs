// Node, Float64. Train on independent static triples. No route generator,
// vehicle identifiers, trajectory or time features. O(N * (spans + F²))
// work, O(F²) accumulated sufficient statistics for F=8 features.
import {createRng} from '../../drf/rng.mjs';
import {createTwoLayerWallModel,twoLayerWallSpans,evaluateWall} from '../../drf/wall.mjs';
import {specularPoints} from '../../drf/specular.mjs';
import {solve,dot} from '../../drf/pspt-math.mjs';
import {heightFeatures} from '../../drf/drive-height.mjs';

function triples(begin,walls,consume){
  let count=0;
  for(let seed=begin;seed<begin+walls;seed++){
    const wall=createTwoLayerWallModel({seed,L:100,wallSide:'upper'}),rng=createRng(seed,'static triples');
    const spans=twoLayerWallSpans(wall);
    for(let i=0;i<16;i++){
      const x=15+70*rng.uniform(),width=2+22*rng.uniform(),sd=.1+.6*rng.uniform();
      const p=Array.from({length:3},()=>[x+width*(rng.uniform()-.5),-30*rng.uniform()]);
      const y=Math.min(...p.map(([a])=>evaluateWall(wall,a,1).value))-2;
      for(const point of p)point[1]+=y;
      const [a,b,c]=p,range=(a,b)=>Math.max(.01,Math.hypot(a[0]-b[0],a[1]-b[1])+sd*rng.normal());
      const echo=a=>Math.min(...specularPoints(spans,a,c).map(r=>r.rho+sd*rng.normal()));
      const r=echo(a),s=echo(b);
      if(!Number.isFinite(r+s))continue;
      consume(heightFeatures(r,range(a,c),s,range(b,c),range(a,b)),a[1]-b[1]);
      count++;
    }
  }
  return count;
}
// Minimize Σ(y-Xβ)² + ||β||², zero intercept by antisymmetry.
const H=Array.from({length:8},(_,i)=>Array.from({length:8},(_,j)=>Number(i===j))),b=Array(8).fill(0);
const train=triples(4710001,2048,(x,y)=>{
  for(let i=0;i<8;i++){
    b[i]+=x[i]*y;
    for(let j=0;j<8;j++)H[i][j]+=x[i]*x[j];
  }
});
const coefficients=solve(H,b);
let base=0,fit=0;
const validation=triples(4720001,512,(x,y)=>{
  base+=(y-x[0])**2;fit+=(y-dot(x,coefficients))**2;
});
console.log(JSON.stringify({node:process.version,train,validation,coefficients,
  rawRMSE:Math.sqrt(base/validation),ridgeRMSE:Math.sqrt(fit/validation)},null,2));
