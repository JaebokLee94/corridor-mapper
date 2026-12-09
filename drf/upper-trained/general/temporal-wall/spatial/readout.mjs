// Call after the public SLAM continuity readout. One instance belongs to one
// trajectory. The model sees only current reported poses, identified reflected
// lengths and previously accumulated evidence. At held frames, reuse the map.
import {selection,shifts} from './policy.mjs';
export async function createWallReadout({vehicles,wallMode,direct}) {
 const key=[direct?'direct':'echo',wallMode,vehicles].join(':'),recipe=selection[key];
 if(!recipe||recipe==='native')return null;
 const [kind,a]=recipe.split('-'),gain=Number(a);
 let previous,output,update;
 if(kind==='bundleMin'||kind==='bundleMulti'){
   const {BundleWall}=await import('./bundle.mjs?v=20261209-joint-direct'),geometry=new BundleWall();
   return {step(wire,report){
     geometry.observe(wire,report.estimatedPoses);
     if(report.curves!==previous){
       previous=report.curves;const delta=geometry.adjust(report.curves,kind==='bundleMulti'),shift=c=>geometry.curves(c,delta,gain);
       output={curves:shift(report.curves),...(report.supportedCurves?{supportedCurves:shift(report.supportedCurves)}:{}),
         ...(report.interpolatedCurves?{interpolatedCurves:shift(report.interpolatedCurves)}:{})};
     }
     return {...report,...output};
   }};
 }
 const {BistaticWallEvidence,ridge,blendCurves}=await import('./geometry.mjs');
 const ev=new BistaticWallEvidence();let predict;
 if(kind==='fieldMean'||kind==='fieldPeak'){
   const [{field},{decodeField},{default:weights}]=await Promise.all([import('./field.mjs'),import('./field-infer.mjs?v=20261208-upper-map-speed'),import('./field-weights.mjs')]);
   predict=view=>decodeField(field(view,vehicles,direct,wallMode),weights,kind==='fieldPeak');
} else if(kind==='offset'||kind==='transport'){
   const [{readFeatures},{calibrated},params]=await Promise.all([import('./features.mjs'),import('./calibration.mjs'),
     kind==='offset'?import('./offset-weights.mjs'):import('./transport-weights.mjs')]);
   const weights=params.getWeights();
   predict=view=>calibrated(readFeatures(view,vehicles,direct),weights,kind==='transport');
}
 return {step(wire,report){
   ev.observe(wire,report.estimatedPoses);
   if(report.curves!==previous){
     previous=report.curves;
     const view=ev.read(report.curves),curve=blendCurves(view,predict(view),gain);
     output={curves:curve,supportedCurves:curve,interpolatedCurves:[]};
   }
   return {...report,...output};
 }};
}
