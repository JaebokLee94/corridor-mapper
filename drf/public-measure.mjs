import {matchesPhysicalSettings} from './paper-preset.mjs?v=20261213-relay';
import {normalizeInput,measureTruthSnapshot} from './scenario.mjs?v=20261213-relay';
import {prepareScenario,warmTruthCache} from './prepare-scenario.mjs?v=20261213-relay';
import {liveDgxInitialHeading} from './live-dgx-heading.mjs?v=20261213-relay';

const publicOrigin='https://jaeboklee94.github.io', endpoint='https://echomap-measure.umkuku-auth.workers.dev/v1/physical';
// Keep cached physical paths and online inference separate. Public clients apply the same seeded noise locally.
export async function fetchPublicScene(rawInput,progress,fetchBlock=fetch){
 const input=normalizeInput(rawInput),measuredInput=rawInput?.rightMethod?{...input,rightMethod:rawInput.rightMethod,slamInitialHeading:rawInput.slamInitialHeading}:input;
 const {requireInitialV1Heading:unused,apMode,...physicalInput}=input;
 if(apMode==='mobile')throw Error('Vehicle AP paths require the local simulator.');
 const before=performance.now(),truth=[],wire=[];let geometry;
 for(let start=1;start<=input.snapshots;start+=12){
   const end=Math.min(start+11,input.snapshots);
   const res=await fetchBlock(endpoint,{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({input:physicalInput,start,end}),signal:AbortSignal.timeout(23000),credentials:'omit',redirect:'error'});
   if(!res.ok)throw Error('H200 HTTP '+res.status);
   const raw=await new Response(res.body.pipeThrough(new DecompressionStream('gzip'))).json();
   if(raw.start!==start||raw.end!==end||raw.frames?.length!==end-start+1)throw Error('Incomplete H200 measurement block');
   if(start===1){geometry=raw.geometry;if(!geometry?.spans||!geometry?.domain)throw Error('H200 geometry missing');
     if (!matchesPhysicalSettings(input,geometry)) throw new Error('DGX returned a different wall length or drive speed');
     const trajectory=input.trajectory??input.route;
     if(trajectory && geometry.wallGeneration?.trajectory!==trajectory)throw Error('H200 does not support the requested trajectory');}
   for(const [k,frame] of raw.frames.entries()){
     if(frame.t!==start+k)throw Error('H200 snapshot out of order');
     const source = frame.t===1 && measuredInput.rightMethod==='spline-slam-range' && measuredInput.slamInitialHeading===true
       ? {...frame,v1InitialHeadingRad:liveDgxInitialHeading(input,geometry,frame.p?.[0],frame.v1InitialHeadingRad)} : frame;
     const measured=measureTruthSnapshot(measuredInput,source);truth.push(measured.truth);wire.push(measured.wire);
   }
   progress(end,input.snapshots);
 }
 return {input,...geometry,truth,wire,simulatorMs:performance.now()-before,measurementBackend:'public-dgx-cuda'};
}
export async function preparePublicScenario(raw,progress=()=>{},options={}){
 const input=normalizeInput(raw);
 if(globalThis.location?.origin!==publicOrigin)return prepareScenario(raw,progress,options);
 if(await warmTruthCache(input)){
   const scene=await prepareScenario(raw,progress,options);return {...scene,measurementBackend:'saved-physical-paths'};
 }
 if(input.apMode!=='mobile'&&input.vehicles<=10&&input.cellStep>=.02&&input.lambda0>0&&input.lambda0<=15&&input.roughness>0&&input.roughness<=10){
   options.onPhase?.('dgx');let last=0;
   try{return await fetchPublicScene(raw,(t,n)=>{last=t;progress(t,n);});}
   catch(err){if(err.message==='Cancelled')throw err;
     options.onPhase?.('local-fallback');
     const scene=await prepareScenario(raw,(t,n)=>progress(Math.max(last,t),n),{onMeasured:options.onMeasured});
     return {...scene,measurementBackend:'browser-fallback'};
   }
 }
 options.onPhase?.('browser');
 return {...await prepareScenario(raw,progress,{onMeasured:options.onMeasured}),measurementBackend:'browser'};
}
