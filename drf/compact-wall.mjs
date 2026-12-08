// Input: the ordinary measured-pose B-spline fit on a 0.2 m grid.
// A feature is centred on a grid column; all quantities use the current prefix.
const clamp=(x,lo,hi)=>Math.max(lo,Math.min(hi,x));
export function compactFeatures(fit) {
  const {x,heights:y,near,prior,points,matches}=fit,n=x.length, f=Array.from({length:n},()=>[]);
  const residual=new Float64Array(n), gram=new Float64Array(n), tangent=new Float64Array(n), weights=new Float64Array(n);
  for(const {x:px,e,g} of matches) {
    const k=clamp(Math.round((px-x[0])/.2),0,n-1);
    residual[k]-=g*e;gram[k]+=g*g;
  }
  for(const [px,py,slope] of points){
    const k=Math.round((px-x[0])/.2);
    if(k<0 || k>=n)continue;
    tangent[k]+=clamp(py+(x[k]-px)*slope-y[k],-3,3);weights[k]++;
  }
  const [e,g,t,w]=[residual,gram,tangent,weights].map(a=>{
    const p=new Float64Array(n+1);
    for(let k=0;k<n;k++)p[k+1]=p[k]+a[k];
    return p;
  });
  const radii=[2,8,20];
  for(let k=0;k<n;k++){
    const yl=y[Math.max(0,k-5)],yr=y[Math.min(n-1,k+5)];
    f[k].push(clamp((yr-yl)/2,-3,3),clamp((yl+yr)*.5-y[k],-2,2),clamp(prior[k]-y[k],-3,3),Math.min(4,near[k])/4);
    for(const r of radii){
      const lo=Math.max(0,k-r),hi=Math.min(n,k+r+1),h=g[hi]-g[lo],c=w[hi]-w[lo];
      f[k].push(clamp((e[hi]-e[lo])/(h+.3),-2,2),Math.min(2,Math.log1p(h)/4),(t[hi]-t[lo])/(c+1),Math.min(2,Math.log1p(c)/4));
    }
  }
  return f;
}
function convolution(rows,layer,nonlinear) {
  const n=rows.length,C=rows[0].length,H=layer.bias.length,K=layer.kernel,R=(K-1)>>1,w=layer.weights;
  const out=Array.from({length:n},()=>new Float64Array(H));
  for(let k=0;k<n;k++)for(let h=0;h<H;h++){
    let v=layer.bias[h];
    for(let q=0;q<K;q++){
      const row=rows[clamp(k+(q-R)*layer.dilation,0,n-1)];
      let ix=(h*K+q)*C;for(let c=0;c<C;c++)v+=row[c]*w[ix+c];
    }
    out[k][h]=nonlinear?Math.max(0,v):v;
  }
  return out;
}
export function compactWall(result,head,features,useFitHeights=false) {
  if(!result.fit)return {curves:result.curves??[],candidates:[]};
  const f=result.fit;
  let rows=features??compactFeatures(f);
  for(let l=0;l<head.layers.length;l++)rows=convolution(rows,head.layers[l],l+1<head.layers.length);
  const curves=result.curves.map(line=>line.map(([x,y])=>{
    const k=Math.round((x-f.x[0])/.2);
    // A shared fit may already include the other estimator's physical readout on its curves.
    return [x,(useFitHeights?f.heights[k]:y)+head.gain*clamp(rows[k][0],-.8,.8)];
  }));
  return {curves,candidates:[]};
}
