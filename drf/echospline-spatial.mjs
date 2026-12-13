// Operating design frozen on separate simulations. Distances and range errors are in metres.
import {exactMedian} from './order-statistic.mjs';

export const echoFitRevision = 'upper-consensus-20261213';
export const spatialInitializer = 'spatial-tangent-20261204';
export const previousSpatialInitializer = 'spatial-tangent';
export const isSpatialInitializer = value => value === spatialInitializer || value === previousSpatialInitializer;
export const physicalDesign = Object.freeze({
  width:12, initialBending:.2, correctionPerEcho:1/1500, temperature:89.60302792121843,
  sigma:.4, detection:.942619356649244, backgroundPerMetre:.000564904483755132
});
const {sigma,detection,backgroundPerMetre}=physicalDesign;
export const missedCost=-(sigma**2)*Math.log(1-detection);
export const matchBudget=sigma**2*Math.log(detection/((1-detection)*backgroundPerMetre*sigma*Math.sqrt(2*Math.PI)));
export const confidenceGap=sigma**2*physicalDesign.temperature*Math.log(2);
const zReference=(1-Math.sqrt(1-.3**2))*2/(sigma*Math.SQRT2/7);
export const midpoint=p=>(p.a[0]+p.b[0])/2;
export const movement=(p,q)=>Math.hypot(p.a[0]-q.a[0],p.a[1]-q.a[1])+Math.hypot(p.b[0]-q.b[0],p.b[1]-q.b[1]);

// Local linear fit to [x_mid(m), range(m)]. Store the intercept weights sparsely,
// aligned by track index, so overlapping endpoint estimates retain their covariance.
export function localLine(track,k){
  const center=midpoint(track[k].p),radius=physicalDesign.width/2;
  let low=0,high=track.length-1;
  if(track.monotone){
    low=k;high=k;
    while(low>0&&Math.abs(midpoint(track[low-1].p)-center)<radius)low--;
    while(high+1<track.length&&Math.abs(midpoint(track[high+1].p)-center)<radius)high++;
  }
  const weights=new Float64Array(high-low+1);
  let mass=0,sx=0,sxx=0,sy=0,sxy=0;
  for(let i=low;i<=high;i++){
    const u=(midpoint(track[i].p)-center)/radius;
    if(Math.abs(u)>=1)continue;
    const w=1-u*u;
    weights[i-low]=w;mass+=w;sx+=w*u;sxx+=w*u*u;sy+=w*track[i].r;sxy+=w*u*track[i].r;
  }
  const det=mass*sxx-sx*sx;
  if(!(det>16*Number.EPSILON*mass*sxx))return null;
  for(let i=low;i<=high;i++){
    const u=(midpoint(track[i].p)-center)/radius;
    weights[i-low]*=(sxx-u*sx)/det;
  }
  return {value:(sy*sxx-sx*sxy)/det,slope:(mass*sxy-sx*sy)/(radius*det),weights,low};
}
export function forecastRange(track,p){
  const last=track.at(-1),line=localLine(track,track.length-1);
  if(!line)return last.r;
  const change=line.slope*(midpoint(p)-midpoint(last.p)),bound=movement(last.p,p);
  return last.r+Math.min(bound,Math.max(-bound,change));
}
export function normalCutoff(a,b,sigmaRange,distance){
  if(!(distance>0))return Infinity;
  return cutoffFromSpread(weightSpread(a,b),sigmaRange,distance);
}
export function weightSpread(a,b){
  let square=0;
  for(let i=Math.min(a.low,b.low);i<Math.max(a.low+a.weights.length,b.low+b.weights.length);i++){
    square+=((a.weights[i-a.low]??0)-(b.weights[i-b.low]??0))**2;
  }
  return Math.sqrt(square);
}
export function cutoffFromSpread(spread,sigmaRange,distance){
  if(!(distance>0))return Infinity;
  const beta=zReference*sigmaRange*spread/distance;
  return beta>=1?Infinity:Math.sqrt(beta*(2-beta));
}
// Estimate range noise using the median absolute deviation of normalized
// three-point interpolation residuals on increasing tracks, as in the calibration.
export function trackNoise(tracks){
  const residuals=[];
  for(const tr of tracks)for(let i=1;i+1<tr.length;i++){
    const a=midpoint(tr[i-1].p),b=midpoint(tr[i].p),c=midpoint(tr[i+1].p);
    if(!(a<b&&b<c))continue;
    const v=(b-a)/(c-a);
    residuals.push((tr[i].r-(1-v)*tr[i-1].r-v*tr[i+1].r)/Math.hypot(1,1-v,v));
  }
  if(!residuals.length)return sigma;
  const center=exactMedian(residuals);
  return exactMedian(residuals.map(v=>Math.abs(v-center)))/.6744897501960817;
}
