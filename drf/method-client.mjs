import {adaptiveClient} from './echo-vehicle-selection/schedule.mjs';
import {usesUpperRouteModel} from './upper-route-revision.mjs?v=20261207-spaced-fit';
import {wallConfiguration} from './map-calibration.mjs?v=20261214-drive';
import {comparisonLane,slamReceiverSettings} from './experiment-settings.mjs?v=20261214-drive&vehicle=1&bank=8&accuracy=20261212&pose=echo-gru1&wall=reflectors1&spline=consensus1&spans=1';
import {rightMethods,isSplineSlam,usesWallMatching,wallMatchingRevision,isGeometrySlam,geometrySlamRevision,isDriveSlam,driveSlamRevision,isFreeSlam,freeSlamRevision,upperSlamRevision,layeredSlamMode} from './right-methods.mjs?v=20261214-drive&vehicle=1&geom=2&spans=1';
// Each worker owns an ordered stream with one outstanding prefix.
function stepClient(worker,init,readStep) {
  let pending,failure,closed=false;
  function reject(error){failure=error;pending?.reject(error);pending=null;}
  function receive(data){
    if(!pending)return;
    if(data.type==='error'){reject(new Error(data.message??data.error));return;}
    pending.resolve(data.type==='initialized'?data.device:readStep(data));pending=null;
  }
  if(worker.on){
    worker.on('message',receive);worker.on('error',reject);
    worker.on('exit',()=>{if(!closed)reject(new Error('Computation worker stopped'));});
  }else{
    worker.onmessage=event=>receive(event.data);
    worker.onerror=event=>reject(new Error(event.message||'Computation worker failed'));
  }
  function request(message){
    if(failure)return Promise.reject(failure);
    if(pending)return Promise.reject(new Error('A worker request is already pending'));
    return new Promise((resolve,reject)=>{
      pending={resolve,reject};
      try{worker.postMessage(message);}
      catch(error){pending=null;reject(error);}
    });
  }
  return {ready:request(init),step:snapshot=>request({type:'step',snapshot}),
    close(){closed=true;reject(new Error('Cancelled'));worker.terminate();}};
}

export function workerMethod(worker,side,input,domain) {
  if(side)({side,input}=comparisonLane(input,side));
  const {vehicles,scene,rightMethod,echoKnotM,echoSupportM,sigmaD,snapshots}=input;
  if(side==='guarded' && rightMethod==='vehicle-adaptive')
    return adaptiveClient(input,domain,(native,cfg,bounds)=>workerMethod(worker,native,cfg,bounds));
  if (side==='guarded' && isSplineSlam(rightMethod)) {
    const init={type:'init',side,vehicles,rightMethod,snapshots,sigmaR:sigmaD};
    if(isDriveSlam(input))return stepClient(worker,{...init,slamModel:driveSlamRevision,slamVariant:rightMethods[rightMethod].slamVariant,wallSide:input.wallSide},data=>data.methods);
    if(input.apMode)init.apMode=input.apMode;
    if(isGeometrySlam(input))return stepClient(worker,{...init,slamModel:usesWallMatching(input)?wallMatchingRevision:geometrySlamRevision,wallSide:input.wallSide},data=>data.methods);
    if(input.directMotionRevision)init.directMotionRevision=input.directMotionRevision;
    if(input.echoRegistrationRevision)init.echoRegistrationRevision=input.echoRegistrationRevision;
    if(input.wideFitRevision && input.slamVariant==='motion')
      return stepClient(worker,{...init,wideFitRevision:input.wideFitRevision,slamVariant:'motion'},data=>data.methods);
    init.echoKnotM=echoKnotM;
    init.echoSupportM=echoSupportM;
    if(isFreeSlam(input))return stepClient(worker,{...init,slamModel:freeSlamRevision,wallSide:input.wallSide},data=>data.methods);
    input=slamReceiverSettings(input);
    if(input.slamVariant==='motion')init.slamVariant='motion';
    const model=upperSlamRevision(input);
    if(model)init.slamModel=model;
    if(input.driveFromEntrance && input.slamForwardOnly)init.exitPriorFrame=100;
    const wallMode=layeredSlamMode(input);
    if(wallMode)init.layeredSlamMode=wallMode;
    if(input.fleetMotionRevision && ['upper','random','straight'].includes(wallMode))init.fleetMotionRevision=input.fleetMotionRevision;
    if(usesUpperRouteModel(input.routeRevision))init.slamRouteModel=input.routeRevision;
    for(const key of ['randomWallReadoutRevision','randomPoseReadoutRevision','independentPoseRevision','echoPoseRevision','splineInitializer','slamMapStride','slamPoseSteps','slamInitialHeading','slamForwardOnly','computeDevice'])
      if(input[key]!=null)init[key]=input[key];
    return stepClient(worker,init,data=>data.methods);
  }
  const overrides=input.mapCalibration?{mapCalibration:input.mapCalibration,wallConfiguration:wallConfiguration(input)}:{};
  if(rightMethod==='pair-extra-trees' && vehicles===10 && input.drivePastEnds)
    overrides.pairScorerRevision='extra-trees-five-20261216';
  if(rightMethod==='vehicle-adaptive')overrides.wallSide=input.wallSide;
  if(side!=='guarded' && input.echoFitRevision)overrides.echoFitRevision=input.echoFitRevision;
  if(side!=='echoSpline' && input.pairFitRevision && rightMethods[rightMethod]?.pairSelector)
    overrides.pairFitRevision=input.pairFitRevision;
  if(input.mapCalibration && input.fleetMotionRevision)overrides.fleetMotionRevision=input.fleetMotionRevision;
  if(input.mapCalibration && input.routeRevision)overrides.routeRevision=input.routeRevision;
  for(const key of ['wideFitRevision','upperMapRevision','sigmaP','splineInitializer','cnnMapStride','cnnResidualWeight','pairMapStride','pairWarmupFrames','slamMapStride','slamPoseSteps'])if(input[key]!=null)overrides[key]=input[key];
  return stepClient(worker,{type:'init',...overrides,side,vehicles,scene,rightMethod,domain,echoKnotM,echoSupportM,snapshots,...(input.echoBackend?{echoBackend:input.echoBackend}:{}),...(input.computeDevice?{computeDevice:input.computeDevice}:{}),sigmaR:sigmaD},
    data=>data.methods);
}

export function workerDisplayField(worker,{nx,ny,domain},numerical) {
  return stepClient(worker,{type:'initDisplay',grid:{nx,ny,domain},numerical},
    ({type,requestId,...frame})=>frame);
}
