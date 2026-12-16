import { EchoComparison } from './echo-comparison.mjs?v=20261214-drive&vehicle=1&accuracy=dec8-fit-v2&pose=echo-gru1&wall=reflectors1&spline=consensus1&spans=1';
// Only declared sensor noise and measured snapshots cross the inference boundary.
let estimator,side;
globalThis.onmessage=async ({data})=>{
  try {
    const allowed=data.type==='init' ? ['type','requestId','sigmaR','sigmaP','vehicles','domain','scene','splineInitializer','cnnMapStride','cnnResidualWeight','pairMapStride','pairWarmupFrames','pairScorerRevision','slamMapStride','slamPoseSteps','slamInitialHeading','slamForwardOnly','exitPriorFrame','slamModel','slamVariant','apMode','wallSide','layeredSlamMode','slamRouteModel','randomWallReadoutRevision','randomPoseReadoutRevision','independentPoseRevision','echoPoseRevision','wideFitRevision','directMotionRevision','echoRegistrationRevision','echoFitRevision','pairFitRevision','upperMapRevision','mapCalibration','routeRevision','fleetMotionRevision','wallConfiguration','echoKnotM','echoSupportM','echoBackend','computeDevice','rightMethod','side','snapshots'] : ['type','requestId','snapshot'];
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
      else{
        methods.echoSpline.device=estimator.deviceInfo('echoSpline');
        methods.guarded.device=estimator.deviceInfo('guarded');
      }
      globalThis.postMessage({type:'candidates',requestId:data.requestId,t:data.snapshot.t,methods});
    } else throw new Error('Unknown comparison message');
  } catch(error) {globalThis.postMessage({type:'error',requestId:data.requestId,message:error.message});}
};
