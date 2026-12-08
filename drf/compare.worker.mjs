import { EchoComparison } from './echo-comparison.mjs?v=20261209-shared-compute';
// Only declared sensor noise and measured snapshots cross the inference boundary.
let estimator,side;
globalThis.onmessage=async ({data})=>{
  try {
    const allowed=data.type==='init' ? ['type','requestId','sigmaR','sigmaP','vehicles','domain','scene','splineInitializer','cnnMapStride','cnnResidualWeight','pairMapStride','pairWarmupFrames','slamMapStride','slamPoseSteps','slamInitialHeading','slamForwardOnly','exitPriorFrame','slamModel','layeredSlamMode','slamRouteModel','independentPoseRevision','echoPoseRevision','upperMapRevision','mapCalibration','routeRevision','fleetMotionRevision','wallConfiguration','echoKnotM','echoSupportM','echoBackend','computeDevice','rightMethod','side','snapshots'] : ['type','requestId','snapshot'];
    if (Object.keys(data).some(k=>!allowed.includes(k))) throw new Error('Non-measurement worker input');
    if (data.type==='init') {
      side=data.side;
      if(side && !['echoSpline','guarded'].includes(side))throw new Error('Unknown estimator side');
      estimator?.close();
      estimator=new EchoComparison({...data,sigmaD:data.sigmaR},data.domain,side);
      await estimator.loadModel({useGpu:true});
      globalThis.postMessage({type:'initialized',requestId:data.requestId,device:estimator.deviceInfo()});
    } else if (data.type==='step') {
      if (!estimator) throw new Error('Comparison worker must be initialized');
      const methods=await (side?estimator.stepSide(side,data.snapshot):estimator.step(data.snapshot));
      if(side)methods.device=estimator.deviceInfo();
      else if(estimator.sharedCompact){
        const device=estimator.deviceInfo();
        methods.echoSpline.device=device;
        methods.guarded.device=device;
      }
      globalThis.postMessage({type:'candidates',requestId:data.requestId,t:data.snapshot.t,methods});
    } else throw new Error('Unknown comparison message');
  } catch(error) {globalThis.postMessage({type:'error',requestId:data.requestId,message:error.message});}
};
