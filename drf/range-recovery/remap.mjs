import {EchoSpline} from '../echospline.mjs?v=20261208-upper-map-speed';
import {localReflectors} from '../slam-echo-only.mjs?v=20261208-upper-map-speed';
import {EchoTangentMap,completeTangentMap} from '../echo-tangent-map.mjs';
import {PairedAssociationMap} from '../paired-association-map.mjs';

/** Fit the currently displayed wall from observed prefix records. Every
 * earlier echo is attached to its latest inferred endpoints. No sensor field
 * is regenerated. The spline is solved once for the current prefix, and prior
 * published pose estimates never enter the evaluator through this function.
 */
export function remapPrefix(base,records,positions,paired){
 const spline=new EchoSpline(base.options),tangents=base.localMap?new EchoTangentMap():null;
 const association=paired?new PairedAssociationMap({step:base.spacing}):null;
 for(const [index,record] of records.entries()){
  const {t,links,scheduled}=record,poses=positions[index]??record.online;
  const configs=links.map(({i,j,paths})=>({i:i+1,j:j+1,pHat_i:poses[i],pHat_j:poses[j],paths}));
  spline.observe({t,configs});
  if(tangents&&(t===1||scheduled))tangents.observe(localReflectors(poses,links,base.sigma),t===1);
  association?.observe({t,poses,links:links.map(({i,j,paths})=>({i,j,paths:paths.map(p=>p.dHat)}))});
 }
 const last=positions[records.length-1]??records.at(-1).online;
 const lines=spline.estimate().curves;
 const baseCurves=tangents?completeTangentMap(tangents.curves(base.sigma),lines,last):lines;
 return association?association.curves(baseCurves):baseCurves;
}
