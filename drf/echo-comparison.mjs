import {createSchedule,withSelection} from './echo-vehicle-selection/schedule.mjs';
export {needsMultiscaleRecovery} from './echo-multiplicity.mjs';
import {upperPairRecipe} from './echo-pair-selection/upper-pair-info.mjs?v=20261208-upper-map-speed&accuracy=dec8-fit-v2';
import {UpperWallTracker} from './upper-wmp.mjs?v=20261212-measured-patches';
import {UpperPatchEvidence,upperPatchRows} from './upper-wmp-evidence.mjs?v=20261213-wide-fit';
import wideMap from './models/wide-map.mjs?v=20261213-wide-fit';
import {wallConfiguration} from './map-calibration.mjs?v=20261214-drive';
import {knownSplineRecipe,configureKnownSpline,compactWall} from './known-spline.mjs?v=20261213-consensus';
import {signalWallArm, supportsDriftMotion, randomWallReadoutFor, randomPoseReadoutRevision, denseEchoPoseRevision, denseEchoRecovery, nearEchoRevision, supportsNearEcho, independentPoseRevision, usesTemporalRangeFit, usesIndependentPoseRevision, supportsIndependentPose} from './near-echo-revision.mjs?v=20261214-drive&accuracy=20261212&pose=echo-gru1&wall=reflectors1';
import {usesSpacedFleet,usesCloseFleet} from './paper-preset.mjs?v=20261214-drive';
import {upperRouteRevision,upperEstimatorRevision,previousUpperEstimatorRevision,usesUpperRouteModel} from './upper-route-revision.mjs?v=20261208-echo-lateral';
import {nearDirectRevision} from './near-direct-revision.mjs?v=20261208-echo-lateral';
import {driveProtocol,makeDriveSlam} from './drive-slam.mjs?v=20261214-drive&spans=1';
import {makeApSlam} from './ap-slam.mjs?v=20261214-drive&spans=1';
import {apLayouts,apLabel,apPlans} from './ap-ranges.mjs?v=20261214-drive';
import {receiverWire,usesAP} from './slam-measurements.mjs?v=20261214-drive';
import {ReportRefinement} from './range-recovery/report-refinement.mjs?v=20261205-v1-heading';
import {JointRangeRecovery} from './joint-range-recovery.mjs?v=20261208-upper-map-speed';
import {createRecoveryPose,recoveryMapPolicy} from './range-recovery-policy.mjs?v=20261204-survey-remap';
import {spatialInitializer,previousSpatialInitializer,isSpatialInitializer,physicalDesign,matchBudget} from './echospline-spatial.mjs?v=20261213-consensus';
import { trajectoryMarginM } from './trajectory-domain.mjs';
import {freeProtocol,makeFreeSlam} from './free-slam.mjs?v=20261214-drive&geom=2&spans=1';
import {geometryProtocol,makeGeometrySlam} from './geometry-slam.mjs?v=20261214-drive&geom=2&spans=1';
import {comparisonLane,customComparison,pairFitRevision,directMotionRevision,echoRegistrationRevision,echoRegistrationRevisions,slamReceiverSettings} from './experiment-settings.mjs?v=20261214-drive&vehicle=1&bank=8&accuracy=20261212&pose=echo-gru1&wall=reflectors1&spline=consensus1&spans=1';
import { isDriveSlam, isGeometrySlam, slamVariantName, isFreeSlam, rightMethods, canonicalRightMethod, echoFamilyDefaults, isGatMethod, isSplineSlam, slamAlgorithmRevision, generalForwardRevision, upperForwardRevision, upperSlamRevision, layeredSlamMode, usesUpperTrainedSlam } from './right-methods.mjs?v=20261214-drive&vehicle=1&geom=2&spans=1';
import { createUpperTrained } from './upper-trained/index.mjs?v=20261214-drive&accuracy=20261212&pose=echo-gru1&wall=reflectors1';
import { modelData, neuralRuntime } from './model-runtime.mjs?v=20261207-general-wall100';
import { splineCnnProposal } from './echospline-cnn.mjs?v=20261119-cnn-stride4&accuracy=20261212';
import { createSplineCnnGpu } from './spline-cnn-gpu.mjs?v=20261119-cnn-stride4';
import { correctFit, residualValue } from './echospline-gbdt.mjs?v=20261204-derived';
import { GatGpr } from './gat-gpr.mjs?v=20261207-general-wall100';
import { EchoArcCNN } from './echoarc-cnn.mjs?v=20261119-cnn-stride4';
import { createSplineGpu } from './spline-gpu.mjs?v=20261119-cnn-stride4';
import { EchoSpline } from './echospline.mjs?v=20261214-drive';
import { GapRangeEvidence } from './bridge-evidence.mjs?v=20261112-chain-tips';
import { PSPT, validateMeasuredSnapshot } from './pspt.mjs?v=20261214-drive';
import { protocolForFleet, selectGuarded, wmpFrame } from './comparison.mjs?v=20261204-surveyed-fleet';
import { computationDevice } from './compute-device.mjs?v=20261214-drive&vehicle=1';

import {makeDirectMotion} from './direct-motion.mjs?v=20261214-drive';
import {makeWideMotion} from './wide-motion.mjs?v=20261214-direct';
import {calibrationFor,createMapCorrection,wall100Revision,wideFitRevision} from './map-calibration.mjs?v=20261214-drive';

const paperSettings = new Map([
  [3, {threshold:6, parameters:{K:8, ext:1.1}}],
  [10, {threshold:6.5, parameters:{frac:.08, sep:1, dup:.7}}],
]);

function upperSlamProtocol(input) {
  const direct=input.rightMethod==='spline-slam-range', revision=upperSlamRevision(input);
  const general=revision===generalForwardRevision;
  const wallReadout=general?'causal forward-motion upper-wall readout':revision===upperForwardRevision
    ? (direct ? (input.vehicles===3?'upper-wall mixture profile':'regional upper-wall profile') : 'spatial CNN on directional ellipse votes')
    : (direct?'learned upper-wall profile':input.vehicles===3?'echo tangent-plane likelihood':'ellipse Hough votes');
  return {...rightMethods[input.rightMethod],id:input.rightMethod,
    name:general?rightMethods[input.rightMethod].name:direct?'EchoSpline-SLAM (Direct Ranges + V1 Initial Heading)':'EchoSpline-SLAM (No Direct Ranges)',
    revision,threshold:null,mapUpdateStride:8,
    description:general?rightMethods[input.rightMethod].description:direct?'Estimates vehicle positions and the upper wall from V1’s initial position and heading, reflected ranges and vehicle-pair distances.':
      'Estimates vehicle positions and the upper wall from surveyed starting positions and reflected ranges.',
    training:general?(direct?'SLAM receiver trained on 512 entrance-to-exit upper-wall routes on the H200, selected on 48 separate development routes.':'Echo-only receiver trained on 512 upper-wall routes, combined with a joint receiver trained on 4,096 routes on the H200. Development selected a 20% joint weight for both fleets.'):revision===upperForwardRevision?'H200, 512 training scenes with smooth left-to-right routes and one upper wall.':'H200, 512 training scenes with varied trajectories and one upper wall. The ten-vehicle No Direct wall readout used 256 of these scenes.',
    parameters:{modelRevision:revision,referenceVehicle:1,useOdometry:false,useDirectRanges:direct,
      knownStartVehicles:direct?'reference-only':'all',knownInitialHeading:direct && !general,...(general?{forwardOnly:true}:{}),
      ...(direct?{knownStartVehicle:1,...(!general?{headingVehicle:1,headingUpdates:1}:{})}:{}),
      poseInputs:direct?'anchor-echoes-and-direct-ranges':'starts-and-echoes',
      wallReadout,
      ...(general?{jointReceiverWeight:direct?0:.2}:{}),
      trainedFleets:[3,10],trainingSnapshots:100,trainingRangeNoiseM:.4}};
}

function baseProtocol(input={}) {
  if(input.rightMethod==='gbdt')input={...input,rightMethod:'wmp'};
  if(input.rightMethod!=null&&!Object.hasOwn(rightMethods,input.rightMethod))throw new RangeError('Unknown right-hand comparison method');
  const initializer=input.splineInitializer??spatialInitializer,spatial=isSpatialInitializer(initializer),legacySpatial=initializer===previousSpatialInitializer;
  const spacing=input.echoKnotM??2,support=input.echoSupportM??(spatial?null:8);
  const measuredDomain={horizontalDomain:'observed vehicle x extrema through the current snapshot',trajectoryMarginM};
  const usesTrajectory=input.rightMethod && !['wmp','arc'].includes(input.rightMethod);
  const current=initializer===spatialInitializer;
  const wallModel=current && input.rightMethod==='spline-cnn-fast';
  const rangeFit=input.rightMethod==='gat-range-fit';
  const directRanges=input.rightMethod==='spline-slam-range';
  const heading=directRanges && input.slamInitialHeading===true;
  const reportRevision=heading?'v1-initial-course-20261205':directRanges?'survey-remap-20261204':slamAlgorithmRevision;
  const recovery=isSplineSlam(input.rightMethod) && !isFreeSlam(input) && !isGeometrySlam(input) && !isDriveSlam(input)?recoveryMapPolicy({direct:directRanges}):null;
  const poseSteps=input.slamPoseSteps??echoFamilyDefaults.slamPoseSteps;
  const mapHead=recovery?.mapHead??'base';
  const bundlePose=poseSteps>0&&(mapHead==='soft'||mapHead==='soft-em');
  const pairedWalls=mapHead==='em'||mapHead==='soft-em';
  const retrainedPair=current && ['pair-ridge','pair-gbdt'].includes(input.rightMethod);
  const modelRevision=wallModel?'20261204-spatial-residual':retrainedPair?'20261204-spatial-pair':rightMethods[input.rightMethod]?.pairSelector?'20261118-pair-selection':
    input.rightMethod==='spline-cnn'?'20261118-rugged-canonical':input.rightMethod==='spline-cnn-fast'?'20261118-cnn-integrated':'20261115';
  const tangent=initializer!=='range-rate';
  const splineRevision=initializer===spatialInitializer?'spatial-tangent-12m-l02-20261204':spatial?'spatial-tangent-12m-uniform-20261203':tangent?'common-tangent-7-linear-lag1':'range-rate-9-quadratic';
  const pairMethod=!!rightMethods[input.rightMethod]?.pairSelector;
  const tunedPairs=input.rightMethod==='pair-extra-trees';
  const derived=pairMethod || input.rightMethod==='spline-cnn-fast';
  const previous=protocolForFleet(input.vehicles).guarded;
  const selected=input.scene==='paper-upper' && paperSettings.get(input.vehicles);
  const guarded=selected ? {...previous, threshold:selected.threshold, previousDevThreshold:previous.threshold,
    parameters:{...previous.parameters,...selected.parameters}, revision:'wm-p-paper-upper-20261114',
    thresholdStatus:'Fixed on separate straight-route upper-wall development seeds.',
    tuning:{...previous.tuning,id:`wmp-paper-upper-${input.vehicles}v-20261114`,screeningScenes:16,scenes:96,testScenes:512,
      sigmaDGeometry:[.33,3],scene:'paper-upper',selection:'Maximum mean final raw Map F1 at 0.4 m across both roughness heights'}} : previous;
  return {echoSpline:{name:'EchoSpline',revision:'multi-echo-bspline-trajectory-2-'+splineRevision,threshold:null,
    parameters:{...measuredDomain,initializer,polynomialDegree:tangent?1:2,...(tangent?{tangentLagFrames:1}:{}),knotSpacingM:spacing,supportDistanceM:support,
      ...(spatial?{windowWidthM:physicalDesign.width,supportPolicy:support===null?'median measured pair midpoint step':'fixed',
        linkGateM:3.25,initialBending:legacySpatial?.4:physicalDesign.initialBending,correctionPerEcho:physicalDesign.correctionPerEcho,
        rangeGateM:Math.sqrt(2*matchBudget),directionTemperature:physicalDesign.temperature}
        :{window:tangent?7:9,rangeGateM:1.5,regularization:.2})},
    wallHypothesis:input.scene==='paper-upper'?'upper':spatial?'both sides below direction confidence 2/3':'select one side by range residual',
    score:spatial?'Gaussian partial one-to-one range likelihood':'robust one-to-one multi-echo range fit',tuning:{id:'single-wall-multiecho',certified:false}},
    guarded:isDriveSlam(input) ? driveProtocol(input) : isGeometrySlam(input) ? geometryProtocol(input) : isFreeSlam(input) ? freeProtocol(input) : usesUpperTrainedSlam(input) ? upperSlamProtocol(input) : isSplineSlam(input.rightMethod) ? {...rightMethods[input.rightMethod],id:input.rightMethod,
      ...(heading?{name:'EchoSpline-SLAM (Direct Ranges + V1 Initial Heading)',description:'V1 supplies its initial position and course. Changes in measured pair distances constrain the startup motion. The wall uses the Direct Ranges map.'}:{}),
      training:'The causal pose refiner was trained offline on 13,312 simulated curved drives on an NVIDIA H200',
      revision:`${reportRevision}-${directRanges?'anchor-direct':'fleet-echo'}-${legacySpatial?'common-tangent-7-linear-lag1':splineRevision}`,
      threshold:null,mapUpdateStride:input.slamMapStride??echoFamilyDefaults.slamMapStride,
      parameters:{initializer:legacySpatial?'common-tangent':initializer,knotSpacingM:spacing,supportDistanceM:input.echoSupportM??(legacySpatial?8:support),
        poseSteps,referenceVehicle:1,knownStartVehicles:directRanges?'reference-only':'all',
        ...(directRanges?{knownStartVehicle:1,gauge:heading?'V1 initial course known; reflection about its course remains ambiguous':'unknown absolute orientation and reflection'}:{}),useDirectRanges:directRanges,useOdometry:false,
        ...(heading?{knownInitialHeading:true,headingVehicle:1,headingUpdates:1,
          reportedPoseUpdate:'initial V1 course and the first 16 range-change intervals update a common position offset',
          reportedWallUpdate:'ordinary range-only SLAM wall estimate'}:{}),
        poseInputs:directRanges?'anchor-echoes-and-direct-ranges':'starts-and-echoes',
        inputs:heading?'one initial V1 position and course, identified pairs, reflected path lengths and direct inter-vehicle distances':directRanges?'one initial V1 position, identified pairs, reflected path lengths, direct inter-vehicle distances':'one survey of initial vehicle positions, identified pairs and reflected path lengths',
        ...(input.slamForwardOnly?{forwardOnly:true,knownInitialHeading:false}:{}),modelRevision:reportRevision,mapHead,bundlePose,pairedWalls,supplementalProfile:!!recovery.profileFactory,
        ...(!directRanges?{reportedPoseUpdate:'current reflected ranges, previous wall tangents and a damped motion prior',
          reportedWallUpdate:'ellipse-normal clustering over the last 34 sampled frames'}:{}),
        ...(recovery.prefixWindow?{wallPoseWindow:recovery.prefixWindow,wallPoseRegistration:'anchored quadratic fit of observed prefix; online positions unchanged'}:{}),
        ...(recovery.profileFactory?{profileStride:3,profileReadout:'gap fill using a snapshot or causal-context height profile selected by the measured-prefix gate'}:{}),
        poseProposal:'causal graph attention, measurement-driven damped motion filters, and a range-conditioned mixture of two motion models',
        poseUpdate:bundlePose?'robust sliding-window pose and wall fit with soft echo association':'survey-constrained causal range-model positions',
        wallReadout:pairedWalls?'local tangent and EchoSpline map with two-wall echo association':'local tangent and EchoSpline map',
        ...(directRanges?{orientationPrior:'learned orientation and handedness of the distance-constrained formation',
          formationRegistration:'rotation and reflection posterior for the initial survey; current echo trajectory and measured pair-distance fit',
          surveyRefreshFrames:8,liveMotionBlend:.5,sparseMapControlPoints:input.vehicles===3?17:null,currentMapRegistration:'replay observed echo ranges from the current estimate of the initial vehicle formation',
          incompleteInitialRanges:'range-geometry fallback; an initially disconnected fleet remains unregistered'}:{})}} : !input.rightMethod || input.rightMethod==='wmp' ? guarded
      : {...rightMethods[input.rightMethod],id:input.rightMethod,threshold:input.rightMethod==='arc'?0.7:null,
        ...(input.rightMethod==='spline-cnn-fast' ? {mapUpdateStride:input.cnnMapStride??echoFamilyDefaults.cnnMapStride,residualWeight:input.cnnResidualWeight??(current?1:echoFamilyDefaults.cnnResidualWeight)} : {}),
        ...(pairMethod ? {mapUpdateStride:input.pairMapStride??(tunedPairs?(current?3:echoFamilyDefaults.pairMapStride):1),
          warmupFrames:input.pairWarmupFrames??(tunedPairs?echoFamilyDefaults.pairWarmupFrames:0)} : {}),
        ...(usesTrajectory?{modelRevision,parameters:{...measuredDomain,
          ...(rangeFit?{postprocessing:'four measured ranges, GAT-initialized local tangent, DBSCAN and GPR',contactWindow:4,maxGpPoints:1500,gpPointSelection:'seed 911, uniform without replacement above the cap'}:{}),
          ...(rightMethods[input.rightMethod].pairSelector?{maxSelectedPairs:10,selectionInterval:10,trainedFleets:[3,5,7,10]}:{})}}:{}),
        training:wallModel?'Distilled CNN with a spatial-fit height-residual model trained on 240 wall and fleet scenes':retrainedPair?'Pair-subset scorer refit on 128 fleet scenes from 16 seed groups, using only current and past measurements':rightMethods[input.rightMethod].pairSelector?'Frozen pair-subset scorer trained on 48 training wall scenes from eight seed groups, with 3, 5, 7 and 10 vehicles; features use current and past observations only':input.rightMethod==='spline-cnn'?'Frozen upper-wall checkpoint refined on 4,736 independent walls with 3- and 10-vehicle measured prefixes':input.rightMethod==='spline-cnn-fast'?'이전 EchoSpline-CNN을 교사로 증류한 고정 체크포인트':'Frozen three-vehicle upper-wall checkpoint',
        revision:rangeFit?'20261115-trajectory-2-range-fit-20261204':usesTrajectory?modelRevision+'-trajectory-2'+(derived?'-'+(legacySpatial&&!pairMethod?'common-tangent-7-linear-lag1':splineRevision):''):modelRevision}};
}

// Same top-ten budget and ten-frame selection blocks as the original learned
// selectors. Only the retained ranges enter the spline. No wall-shape inputs.
function reducedFit(input){
  if(input.pairFitRevision!==pairFitRevision || !rightMethods[input.rightMethod]?.pairSelector)return null;
  const small=input.vehicles===3;
  return {spacing:input.echoKnotM??2,support:input.echoSupportM??(small?3:1),bending:2,
    iterations:small?10:15,stride:1,consensusRadius:small?5:8};
}

export function echoProtocol(input={}) {
  if(customComparison(input)){
    const describe=slot=>{
      const lane=comparisonLane(input,slot);
      const id=lane.side==='echoSpline'?'echoSpline':lane.input.rightMethod??'wmp';
      return {...echoProtocol(lane.input)[lane.side],id};
    };
    return {echoSpline:describe('echoSpline'),guarded:describe('guarded')};
  }
  if(input.rightMethod==='vehicle-adaptive'){
    const {echoSpline}=echoProtocol({...input,rightMethod:'wmp'});
    const id=input.rightMethod,{name,description}=rightMethods[id];
    return {echoSpline,guarded:{...echoSpline,id,name,description,revision:'vehicle-adaptive-20261214',
      training:'Pair scores use measured positions. With noisy positions, a second network predicts vertical displacement error from eight position reports. Both were trained on 480 synthetic upper-wall runs.',
      parameters:{...echoSpline.parameters,positionReports:10,rangingVehicles:5,requestedPairs:10,maxReplacements:1,selectionInterval:1,selectionStage:'before ranging'}}};
  }
  const protocol=baseProtocol(input);
  const reduced=reducedFit(input);
  const wallMode=layeredSlamMode(input);
  if(!isFreeSlam(input) && !isGeometrySlam(input) && !isDriveSlam(input) && input.slamForwardOnly && isSplineSlam(input.rightMethod) && !usesUpperTrainedSlam(input)){
    const p=protocol.guarded.parameters,direct=input.rightMethod==='spline-slam-range';
    const routeRevision=input.routeRevision??input.slamRouteModel;
    const independent=usesUpperRouteModel(routeRevision) && (wallMode==='upper'||wallMode==='random');
    const refitted=independent && routeRevision===upperRouteRevision;
    const spaced=usesSpacedFleet(input.fleetMotionRevision) && (refitted || wallMode==='straight');
    const directRefit=spaced && direct && usesCloseFleet(input.fleetMotionRevision);
    const echoRefit = input.echoPoseRevision === nearEchoRevision && supportsNearEcho(input, wallMode);
    const randomFleet = directRefit && wallMode === 'random' && input.vehicles === 10;
    protocol.guarded={...protocol.guarded,revision:echoRefit?nearEchoRevision:directRefit?nearDirectRevision:spaced?upperEstimatorRevision:refitted?previousUpperEstimatorRevision:independent?'independent-upper-20261207':generalForwardRevision,
      training:echoRefit?'A graph recurrent model fitted on 480 variable-speed seeds and 96 separate standard-speed seeds on H200 estimates lateral motion from surveyed starts and wall reflections. The same weights serve both upper-wall curved routes.':randomFleet?'Causal temporal convolution trained on 480 paired upper-wall fleet geometries on the H200. The random ten-vehicle configuration was selected on separate development data.':directRefit?'Inter-vehicle range correction fitted on 48 near-wall seeds on the H200. The curved and straight readouts were selected on 16 separate development seeds, shared across fleet sizes.':spaced?'Model selected for the spaced upper-wall routes with 3 and 10 vehicles on the H200. Training and development used separate scenes.':refitted?'H200 training on 192 seeds per upper-wall route, selected on 24 separate seeds per route with 3 and 10 vehicles.':independent?'Shared range model trained on 256 independent seeds per upper route on the H200. Model selection used 32 other seeds.':wallMode?'Range models trained on diverse 100 m routes on the H200.':'Shared forward increment fit on four 100 m corridor configurations.',
      description:rightMethods[input.rightMethod].description,parameters:{
        useOdometry:false,useDirectRanges:direct,referenceVehicle:1,knownStartVehicles:direct?'reference-only':'all',
        knownInitialHeading:false,forwardOnly:true,poseInputs:p.poseInputs,
        ...(!wallMode && (input.driveFromEntrance || input.exitPriorFrame===100)?{exitPriorFrame:100}:{}),
        poseUpdate:echoRefit?'native forward coordinate and recurrent lateral displacement from identified wall reflections':randomFleet?'causal temporal convolution on the measured ranges and native pose history, followed by direct-range projection':directRefit?(wallMode==='straight'?'measured-edge projection with bounded straight-lane height correction':'causal graph GRU correction and measured-edge projection'):wallMode?'trained causal range estimator with positive forward increments':'causal range proposal with fitted forward speed and a constrained relative displacement',
        wallReadout:directRefit&&wallMode==='straight'?(input.vehicles===10?'physical EchoSpline with fixed lane heights estimated from accumulated direct ranges':'physical EchoSpline on native three-vehicle mapping poses'):(spaced || refitted)?'Upper wall estimated from the measured echoes and the causal vehicle estimates':independent?(direct?'physical EchoSpline fitted to measured reflections on estimated poses':'shared learned wall profile fitted to measured range evidence'):wallMode?'development-selected wall readout on estimated poses':'local tangent and EchoSpline on the reported world positions',
        ...(wallMode?{wallMode,trainedFleets:[3,10],trainingSnapshots:100,
          wallInterpolation:'short linear spans within a single wall, gated by support and endpoint tangents',maxWallGapM:5}:{}),
        ...(direct?{knownStartVehicle:1,incompleteInitialRanges:'unregistered vehicles remain in a relative frame'}:{})
      }};
    if (usesIndependentPoseRevision(input.independentPoseRevision) && spaced && supportsIndependentPose(input,wallMode)) {
      const base=protocol.guarded;
      protocol.guarded={...base,baseRevision:base.revision,revision:input.independentPoseRevision,
        training:'Range models fitted on H200 with 256 scene seeds, three upper-wall routes, both speed settings and fleets of 3 and 10. Model selection used 32 separate seeds.',
        parameters:{...base.parameters,poseUpdate:direct?'Development-selected causal pose correction from the V1 survey, reflected paths and measured direct ranges':'Causal recurrent and temporal-convolution estimates from starting positions and reflected ranges',
          wallReadout:direct?'Development-selected wall readout using corrected poses and reflected ranges':'Physical EchoSpline fitted to the reflected paths on the corrected vehicle positions'}};
      if (usesTemporalRangeFit(input.independentPoseRevision)) {
        protocol.guarded.parameters.poseUpdate=direct
          ? 'Temporal signatures of reflected and direct ranges with rotation and reflection registration of the measured fleet'
          : wallMode==='upper' && input.vehicles===10
            ? 'Pairwise echo history and a forward-speed model with lateral scan registration'
            : 'Pairwise echo history and a forward-speed model';
        protocol.guarded.parameters.wallReadout='Upper-wall readout selected on separate development seeds from measured reflections and estimated vehicle positions';
        if (!direct && input.independentPoseRevision === denseEchoPoseRevision) {
          protocol.guarded.parameters.denseInitialEchoRecovery = denseEchoRecovery(input.vehicles,wallMode,input.sigmaD);
          protocol.guarded.parameters.denseInitialEchoRule = 'At the start, more than half of all fleet pairs must each have at least seven feasible echoes separated by three combined range standard deviations.';
        }
        if (!direct && echoRefit && wallMode === 'random' && input.vehicles === 10 && input.snapshots === 100 &&
            input.independentPoseRevision === independentPoseRevision && input.randomPoseReadoutRevision === randomPoseReadoutRevision) {
          protocol.guarded.parameters.randomPoseReadoutRevision = randomPoseReadoutRevision;
          protocol.guarded.parameters.poseUpdate += '; a 24-unit causal GRU refines reported positions using the measured echoes and native pose history';
          protocol.guarded.training += ' The reporting GRU was trained on 512 independent H200 seeds and selected on 64 separate development seeds.';
        }
        if (direct && input.independentPoseRevision === independentPoseRevision) {
          protocol.guarded.training+=' Range registration and wall residuals fitted on 192 additional H200 seeds, with 16 development seeds and native route speeds.';
          protocol.guarded.parameters.poseUpdate='MDS registration and causal recurrent correction followed by a joint fit of direct ranges, reflected paths and wall heights';
          protocol.guarded.parameters.wallReadout='Joint wall adjustment and spatial residuals from accumulated echoes and estimated vehicle positions';
        }
        if (wallMode === 'random' && input.snapshots === 100 && input.independentPoseRevision === independentPoseRevision &&
            input.randomWallReadoutRevision) {
          const readout = randomWallReadoutFor(input);
          if (readout) {
            protocol.guarded.parameters.randomWallReadoutRevision = input.randomWallReadoutRevision;
            protocol.guarded.parameters.randomWallReadout = readout;
            if (direct && input.vehicles === 10)
              protocol.guarded.parameters.wallReadout = 'Within shared coverage, use 25% of the SLAM wall height and 75% of an echo map initialized from first-frame SLAM position estimates';
            if (readout.startsWith('field-')) {
              protocol.guarded.parameters.wallReadout += '. Refine wall heights using the reported poses, reflected ranges and a second physical EchoSpline fit.';
              protocol.guarded.training += ' Spatial wall corrections were trained on 512 random-curve seeds, with 48 separate development seeds.';
            }
            const signals = readout === 'field-signals';
            const jointCov = readout === 'field-jointcov';
            const usesOmit = readout === 'field-omit' || jointCov || signals;
            if (readout === 'field-directional' || readout === 'field-drift' || usesOmit) {
              protocol.guarded.parameters.poseUpdate += '. Fuse fleet centre and displacement with learned directional uncertainty using ranges and the previous preliminary map.';
              protocol.guarded.parameters.wallReadout += ' Each refresh re-estimates the observed trajectory prefix for EchoSpline without changing previously reported positions.';
              protocol.guarded.training += ' The motion model used 512 random-route seeds. The wall mixture used 256 of these seeds.';
            }
            if (readout === 'field-drift' || (usesOmit && supportsDriftMotion(input.rightMethod,input.vehicles))) {
              protocol.guarded.parameters.wallReadout += ' At each map refresh, jointly adjust wall heights and common shifts over the observed prefix using shortest reflected ranges. These shifts only affect the new map.';
              protocol.guarded.training += ' The loss includes fleet displacement errors over 5, 10, 25 and 50 steps after forward projection.';
            }
            if (signals) {
              const arm = signalWallArm(input.rightMethod,input.vehicles);
              protocol.guarded.parameters.wallFeatures = arm;
              if (direct || input.vehicles === 10)
                protocol.guarded.parameters.poseUpdate += ' Use a separate past wall for each vehicle and damp weakly observed directions.';
              protocol.guarded.parameters.wallReadout += ' Apply a spatial correction to supported wall heights with the existing trajectory.';
              const steps = arm === 'plus' ? 2900 : 1450;
              protocol.guarded.training += ' Three wall networks were fitted on 1,152 random-route seeds for '+steps+' steps each. Selection used separate development seeds.';
            }
            if (readout === 'field-omit' || jointCov) {
              protocol.guarded.parameters.poseUpdate += ' Use a separate past wall for each vehicle and damp weakly observed directions.';
              protocol.guarded.training += ' The wall readout was fitted on 1,152 additional random-route seeds with four observation policies.';
              protocol.guarded.parameters.wallReadout += " Feedback uses only past reflected pairs that do not involve the target vehicle. Refine the output wall with corrected positions and measured ranges.";
            }
            if (jointCov) {
              protocol.guarded.parameters.poseUpdate += ' Every five snapshots, jointly refine fleet translation, rotation and wall heights using reflected ranges.';
              protocol.guarded.parameters.wallReadout += ' The joint fit uses a learned covariance between wall and fleet errors.';
              protocol.guarded.training += ' Three conditional models used 1,152 random-route training seeds.';
            }
            if (readout === 'field-formation') {
              protocol.guarded.parameters.poseUpdate += '. A causal per-vehicle GRU uses ranges and the previous preliminary map to refine the fleet centre, rotation and relative positions.';
              protocol.guarded.parameters.wallReadout += ' At each x, softmax weights combine this map, a physical refit at the corrected positions and the transported map.';
              protocol.guarded.training += ' The formation GRU and wall mixture were each trained on 256 seeds.';
            }
          }
        }
      }
    }
  }
  for(const [side,id] of [['echoSpline','echoSpline'],['guarded',input.rightMethod??'wmp']]){
    if(side==='guarded' && reduced)continue;
    if(side==='guarded' && (isFreeSlam(input)||isGeometrySlam(input)||isDriveSlam(input)))continue;
    const policy=calibrationFor(input,id);
    if(policy){
      const original=protocol[side];
      if(policy.choice===wideFitRevision){
        protocol[side]={...original,revision:original.revision+'-'+wideFitRevision,
          training:original.training+' Height residuals fitted on 96 independent upper-wall seeds at both speeds. Support and gain selected on 24 separate seeds.',
          parameters:{...original.parameters,mapCalibration:wideFitRevision,
            ...(policy.reach?{supportDistanceM:policy.reach,supportPolicy:'fixed',wallSidePrior:policy.side}:{})}};
        continue;
      }
      protocol[side]={...original,revision:original.revision+'-'+wall100Revision+(policy.upperRouteFit?'-upper-routes-v3':''),
        ...(id==='wmp'?{threshold:original.threshold+policy.offset,thresholdStatus:'Fitted on independent 100 m development scenes.'}:{}),
        ...(policy.side?{wallHypothesis:policy.side}:{}),
        ...(policy.upperRouteFit?{training:'Shared 4 m support and a height correction fitted on 48 training seeds per upper-wall route, selected on 24 other seeds per route for 3 and 10 vehicles. The pair scorer is retained.'}:policy.cnnHead?{training:'The original CNN backbone is frozen. Its final 64-channel convolution was refitted on 34 entrance-to-exit training seeds in each of five wall configurations.'}:policy.pairRefit?{training:'Pair-subset scorer refitted on 18 training seeds in each of five 100 m configurations, using block-end map F1.'}:
          policy.weights?{training:'Final height correction fitted on 34 training seeds in each of five 100 m configurations and both fleet sizes.'}:
          isGatMethod(id) && !policy.choice.includes('mirror')?{training:'Frozen GAT attention layers with a development-selected reflection-point head refitted on 100 m simulations.'}:{}),
        parameters:{...original.parameters,mapCalibration:policy.choice,pooledCandidate:policy.common,
          usesConfigurationSpecificFit:policy.choice!==policy.common,
          ...(policy.reach?{supportDistanceM:policy.reach,supportPolicy:'fixed'}:{}),...(policy.side?{wallSidePrior:policy.side}:{})}};
    }
  }
  for(const [side,id] of [['echoSpline','echoSpline'],['guarded',input.rightMethod]]){
    const recipe=knownSplineRecipe(input,id);
    if(recipe){
      const base=protocol[side];
      const common={...base.parameters,knotSpacingM:recipe.spacing,supportDistanceM:recipe.support,
        initialBending:recipe.bending,maximumFitIterations:recipe.iterations,refinementFrameStride:recipe.stride};
      if(recipe.consensusRadius){
        protocol[side]={...base,revision:input.echoFitRevision,wallHypothesis:'upper',
          tuning:{id:input.echoFitRevision,developmentSeeds:24,certified:false},
          parameters:{initializer:common.initializer,horizontalDomain:common.horizontalDomain,
            trajectoryMarginM,knotSpacingM:recipe.spacing,supportDistanceM:recipe.support,supportPolicy:'fixed',
            initialBending:recipe.bending,maximumFitIterations:recipe.iterations,refinementFrameStride:recipe.stride,
            correctionPerEcho:common.correctionPerEcho,rangeGateM:common.rangeGateM,
            tangentFit:'robust upper ellipse support',radiusFrames:recipe.consensusRadius,
            slopeStep:.025,maxAbsSlope:1,fallbackWindowM:physicalDesign.width}};
      }else if(id==='spline-cnn-fast'){
        protocol[side]={...base,revision:base.revision+'-known-pose-full-fit-20261212',
          training:'The compact CNN was trained on 32 upper-wall seeds. Multiple resolved echoes select the original full fit and frozen 23-channel CNN with spatial residual correction.',
          parameters:{...common,distinctEchoGapSigma:3*Math.SQRT2,multiEchoFractionThreshold:.5,
            wallReadout:'compact or multiscale CNN according to measured echo multiplicity',
            multiEchoFit:{knotSpacingM:2,supportDistanceM:calibrationFor(input,id)?.reach,
              initialBending:physicalDesign.initialBending,maximumFitIterations:10,refinementFrameStride:1}}};
      }else{
        protocol[side]={...base,revision:base.revision+'-known-pose-20261208',
          training:'Physical B-spline parameters fitted on upper-wall vehicle paths',parameters:common};
      }
    }
  }
  const wide=usesWideMap(input);
  if (wide && canonicalRightMethod(input.rightMethod)==='wmp') {
    const base=protocol.guarded;
    protocol.guarded={...base,revision:input.wideFitRevision,
      training:'WM-P patch height, orientation and eligibility learned on 96 random upper-wall seeds across both speeds and fleet sizes. A separate 24 seeds selected the readout.',
      parameters:{...base.parameters,patchReadout:wideMap.settings.wmp}};
  } else if (usesUpperWmp(input)) {
    const base=protocol.guarded;
    protocol.guarded={...base,revision:input.upperMapRevision+'-measured-patches-20261212',training:'Upper-wall patch readout fitted on 32 independent seeds across three routes and two fleet sizes.',
      parameters:{...base.parameters,birthStride:2,gridWidth:100,gridHeight:100,patchLogitOffset:-1,patchReadout:'Original WM-P tracker and threshold when most echo-bearing pairs have separated echoes; otherwise compact tracker and patch correction'}};
  }
  if (usesTemporalGat(input)) {
    const gp=wide?wideMap.settings[input.rightMethod]:null;
    protocol.guarded = {...protocol.guarded, revision:wide?input.wideFitRevision:input.upperMapRevision,
      ...(wide && input.rightMethod==='gat'?{description:'Temporal graph attention estimates reflection points from measured echo tracks. Gaussian process regression fits a wall through the binned points.'}:{}),
      training:wide?'Temporal graph attention fine-tuned on 96 random upper-wall seeds across both speeds and fleet sizes. A separate 24 seeds selected GPR parameters.':'Temporal graph attention fitted on 32 independent upper-wall seeds across three routes, using a shared H200 checkpoint.',
      parameters:{windowLags:[0,1,2,4,8,14,22], coordinateFrame:'current measured ellipse midpoint',
        supportBinM:gp?.bin??1.5, gpLengthM:gp?.length??6, gpNoise:gp?.noise??.12, maxGapM:gp?.maxGap??10, ...(gp?{uncertaintyCut:gp.cut}:{}),
        rangeFit:input.rightMethod==='gat-range-fit',
        ...(input.rightMethod==='gat-range-fit'?{rangeFitWindow:4, correctionScaleM:.75}:{})}};
  }
  if(reduced){
    const g=protocol.guarded;
    protocol.guarded={...g,revision:g.revision+'-'+pairFitRevision,wallHypothesis:'upper',
      tuning:{id:pairFitRevision,developmentSeeds:48,certified:false},
      parameters:{...g.parameters,knotSpacingM:reduced.spacing,supportDistanceM:reduced.support,
        initialBending:reduced.bending,maximumFitIterations:reduced.iterations,
        radiusFrames:reduced.consensusRadius,tangentFit:'robust upper ellipse support on selected pairs',
        slopeStep:.025,maxAbsSlope:1,fallbackWindowM:physicalDesign.width}};
  }
  const pairRecipe=upperPairRecipe(input,input.rightMethod);
  if(pairRecipe){
    const learnt=pairRecipe.arm!=='base';
    protocol.guarded={...protocol.guarded,revision:'upper-map-speed-fit-20261208',
      training:learnt?'Pair-subset ranking was fitted on 32 independent upper-wall training seeds on NVIDIA H200. One policy was selected across three routes and both fleet sizes using 12 separate development seeds.':'The original subset ranking is retained. The current map parameters were selected across the three routes and both fleet sizes using 12 separate development seeds.',
      parameters:{...protocol.guarded.parameters,maxSelectedPairs:10,selectionInterval:pairRecipe.arm==='swift'?20:pairRecipe.arm==='responsive'?5:10,
        trainedFleets:learnt?[3,10]:protocol.guarded.parameters.trainedFleets,knotSpacingM:input.echoKnotM??pairRecipe.spacing,supportDistanceM:input.echoSupportM??pairRecipe.reach,
        retainedPairsAtThree:pairRecipe.arm==='all'?'all surveyed pairs':'scored',withinPairRangeSeparationSigma:pairRecipe.merge,heightReadout:pairRecipe.kind}};
  }
  if(!isFreeSlam(input) && !isGeometrySlam(input) && !isDriveSlam(input) && input.directBank)protocol.guarded={
    id:'spline-slam-range',name:input.directPredict?'Direct Predict · V1 heading (local)':'Direct Bank C · V1 heading (local)',
    revision:input.directPredict?'direct-predict-facet-dwell-6':'direct-bank-c-20261209',
    curves:true,threshold:null,description:input.directPredict
      ? 'Direct Predict uses nine fleet motion forecasts to estimate the fleet and wall. It matches reflected ranges across snapshots to refine fleet position and orientation, and reduces drift when the measurements indicate a stop. V1’s position and heading are supplied once at the start.'
      : 'The local Direct Bank C service receives V1’s initial position and heading once, then only measured direct and reflected ranges. It returns the vehicle tracks and a wall at the end of the requested sequence.',
    parameters:{referenceVehicle:1,knownStartVehicle:1,knownStartVehicles:'reference-only',
      knownInitialHeading:true,headingVehicle:1,headingUpdates:1,useDirectRanges:true,useOdometry:false,
      forwardOnly:false,poseInputs:'anchor-echoes-and-direct-ranges',wallReadout:'end of requested prefix',
      trainedFleets:[3,10],trainingSnapshots:100,trainingRangeNoiseM:.4},
  };
  if(wide && input.slamVariant==='motion' && isSplineSlam(input.rightMethod)){
    const id=input.rightMethod,direct=id==='spline-slam-range';
    const current=direct && input.directMotionRevision===directMotionRevision;
    const registered=current && echoRegistrationRevisions.includes(input.echoRegistrationRevision);
    const bank=registered && input.echoRegistrationRevision===echoRegistrationRevision;
    const windowed=bank || (registered && input.echoRegistrationRevision==='echo-window-20261214');
    protocol.guarded={id,revision:registered?input.echoRegistrationRevision:current?directMotionRevision:wideFitRevision,name:slamVariantName(id,'motion'),slamVariant:'motion',
      curves:true,threshold:null,mapUpdateStride:5,description:bank
        ?'After aligning up to 16 recent scans, the model scores 27 fleet pose hypotheses against reflected ranges. A causal GRU calibrates the pose correction and the wall estimate.'
        :windowed
        ?'A learned motion prior and up to 16 recent reflection profiles jointly refine fleet poses and realign the wall map.'
        :registered
        ?'A learned motion prior and repeated wall echoes constrain fleet translation and rotation.'
        :'Range-based recurrent estimates with a learned motion prior.',
      training:bank?'The hypothesis filter and wall model were trained on 15,872 scenes from 3,968 seeds with Standard and Strong speeds and fleets of 3 and 10. Accuracy can fall on other drives or steeper walls.':
        windowed?'The rolling model was trained on 15,872 scenes from 3,968 seeds with Standard and Strong speeds and fleets of 3 and 10. Accuracy can fall on other drives or steeper walls.':
        current?'Motion and wall model trained on 1,984 seeds with Standard and Strong speeds, 3 and 10 vehicles. Accuracy can fall on other drives or steeper walls.':
        'Two-layer GRU trained on 384 upper-wall seeds with both speeds, 3 and 10 vehicles and both measurement modes. Map fusion chosen on 24 separate seeds.',
      parameters:{referenceVehicle:1,knownStartVehicles:direct?'reference-only':'all',...(direct?{knownStartVehicle:1}:{}),
        knownInitialHeading:false,useDirectRanges:direct,useOdometry:false,forwardOnly:false,
        poseInputs:direct?'anchor-echoes-and-direct-ranges':'starts-and-echoes',
        mapUpdateStride:5,trainingSnapshots:100,trainingRangeNoiseM:.4,
        ...(bank?{
          hypothesisCount:27,historySnapshots:8,likelihoodKnots:51,persistence:.72,
          offsetsXM:[-2.5,0,2.5],offsetsYM:[-1,0,1],offsetsYawRad:[-.08,0,.08],
          poseUpdate:'The motion prior uses V1’s initial position, elapsed time, learned mean progress, direct ranges and echoes. A robust reflected range likelihood scores 27 rigid offsets against a 51-knot wall from the previous eight scans. Each update retains 72% of the previous hypothesis weights and mixes in a 28% uniform prior. A causal GRU refines the fleet pose without APs.',
          wallReadout:'A spatial GRU combines corrected echo profiles with the 16-scan estimate every five snapshots and on the final frame. Previously reported poses stay unchanged.'
        }:windowed?{
          poseUpdate:'The motion prior uses V1’s initial position, elapsed time, learned mean progress, direct ranges and echoes. The latest 16 reflection profiles refine fleet translation and rotation without APs. Previously reported positions stay unchanged.',
          wallReadout:'Recent echoes are projected again with the revised poses. The wall map updates every five snapshots and on the final frame.'
        }:registered?{
          poseUpdate:'A recurrent model uses V1’s initial position, elapsed time, learned mean progress, direct ranges and echoes. After range fitting, reflection profiles from 1, 4 and 12 snapshots earlier refine fleet translation and rotation without APs.',
          wallReadout:'The wall estimate uses aligned reflection profiles and the recurrent map. Updates occur every five snapshots and on the last frame.'
        }:current?{
          poseUpdate:'Pair and vehicle GRUs use the V1 start, elapsed time, learned mean progress, direct ranges and echoes. Range fitting refines the formation. No AP measurements.',
          wallReadout:'A spatial GRU combines accumulated observations at 1 m knots. The map updates every five snapshots and on the last frame.'
        }:{
          poseUpdate:'Measured ranges, surveyed start and elapsed snapshots with a learned mean advance and GRU residuals.',
          directRefinementSteps:direct?12:0,
          wallReadout:'Recurrent height votes with 25% EchoSpline where supported. Updated every five snapshots and on the last frame.'
        })}};
  }else if(input.slamVariant==='motion' && isSplineSlam(input.rightMethod)){
    const receiver=slamReceiverSettings(input);
    // The physical scene and left reference never inherit the archived motion prior.
    protocol.guarded=receiver!==input?echoProtocol(receiver).guarded:
      {...protocol.guarded,slamVariant:'motion',name:slamVariantName(input.rightMethod,'motion')};
  }
  if(input.apMode){
    const g=protocol.guarded,mode=input.apMode;
    const direct=input.rightMethod==='spline-slam-range';
    if(!isGeometrySlam(input)||!usesAP(input.rightMethod,mode)||g.slamVariant!=='geometry'||
        !Object.hasOwn(apLayouts,mode))throw new RangeError('Unsupported AP receiver');
    g.revision+=direct?'-direct-ap-1':'-ap-3';
    const plan=apPlans[mode];
    g.name=direct?slamVariantName(g.id,g.slamVariant,apLabel(mode)):g.name+' + '+apLabel(mode);
    g.description='Initial survey, reflected paths and one-way ranges to fixed APs with known coordinates.';
    Object.assign(g.parameters,{apMode:mode,poseInputs:'starts-echoes-ap',
      poseUpdate:'Echo registration, continuity and AP range residuals with four damped Gauss-Newton steps',
      apContinuitySdM:apLayouts[mode].length===2 ? .8 : g.parameters.priorSd,
      ...(plan?{allocation:plan.mode,
        ...(plan.limited?{requiresLineOfSight:true,maxAPRangeM:plan.maxRangeM,readingsPerVisibleAP:plan.m,maxReadingsPerVehicle:plan.m*2}:
          plan.mode==='target'?{targetVarianceM2:plan.threshold,maxReadingsPerVehicle:plan.m*4}:
          {meanReadingsPerVehicle:plan.m*2,maxReadingsPerVehicle:plan.m*(plan.mode==='uniform'?2:4)}),
        noiseAssumption:plan.limited?'Independent repeats at constant pose for each available link':'Independent repeats at constant pose, first pair included'}:{}),
      fixedAPs:apLayouts[mode].map(p=>p.slice())});
    if(plan?.m===1){
      g.revision+='-single-ap15-gap40-recover';
      if(direct && plan.positiveX)Object.assign(g.parameters,{
        minVehicleXM:apLayouts[mode][0][0],commonRotation:'Fit one fleet angle around the AP midpoint with a range likelihood penalty on complete pairs after the survey',
        maxRotationSteps:4,rangeRecovery:'Retry from two AP circles if mean squared standardized range residual exceeds 2. Keep the lower range loss.',
        maxRecoveryRangeSteps:6});
      Object.assign(g.parameters,{readingsPerVisibleAP:1,
        noiseAssumption:'One independent range measurement per available vehicle–AP link per snapshot.'});
    }
    if(plan?.timed)Object.assign(g.parameters,{
      noiseAssumption:'Independent, zero-mean errors. Survey at snapshot 1, then 12 readings per AP over 0.30 snapshot intervals, ending 0.10 before each echo.',
      apTiming:{durationFrames:.30,delayFrames:.10,alignment:'Causal linear extrapolation of successive mean ranges'}});
    if(direct){
      g.description='Initial survey of V1, reflected paths, direct vehicle ranges and two fixed APs measured from the first snapshot.';
      g.training+=' The continuity weights were trained on '+(plan?.m===1?'1,228,800':'819,200')+' independent static layouts with simulated range and proposal errors.';
      if(plan?.m===1)g.training+=' The same network was then refined on 819,200 static parallel, rotated and scattered layouts. Each vehicle–AP link supplied one noisy range per layout. No trajectory was used.';
      Object.assign(g.parameters,{poseInputs:'anchor-echoes-and-direct-ranges',initialFrame:'V1 and two fixed APs',
        poseUpdate:'Joint direct and AP range fit with a learned per-vehicle continuity weight',
        poseSteps:4,rangeSteps:6,firstAPSnapshot:1});
      delete g.parameters.apContinuitySdM;
      delete g.parameters.rangePriorSd;
    }
    if(plan?.limited){
      g.revision+='-visibility-1';
      g.description+=' AP ranges require line of sight within '+plan.maxRangeM+' m.';
      const sparse=!direct||input.vehicles<=3;
      Object.assign(g.parameters,{
        incompletePairPriorSdM:.8,
        ...(sparse?{wallReadout:'Separate EchoSpline fit using pairs with two-site support in the last four snapshots',
          mapGraceSnapshots:3}:{outageRefinement:'Up to three joint updates with direct, AP and reflected ranges when a vehicle has no AP and each vehicle has at least three direct links'})
      });
    }
  }
  // New through-route runs use the compact scorer. Preserve recorded pre-through-route experiments.
  if(input.rightMethod==='pair-extra-trees' && input.vehicles===10 &&
      (input.drivePastEnds || input.pairScorerRevision==='extra-trees-five-20261216')){
    const g=protocol.guarded;
    g.modelRevision='extra-trees-five-20261216';
    g.revision+='-'+g.modelRevision;
    g.training='64 ExtraTrees, depth up to 7, trained on 15,234 measured pair subsets. The target equally weights mean observed-wall F1 and final whole-wall F1, relative to the candidate mean.';
    g.parameters={...g.parameters,selectionInterval:10,maxSelectedPairs:10,pairFeatureCount:5,
      pairFeatures:['pair_count','previous_overlap','baseline_std','midpoint_x_span','midpoint_x_std']};
  }
  const params=protocol.guarded.parameters;
  if(input.wallSide==='upper' && (isDriveSlam(input) || params?.wallFit?.consensusRadius))
    params.wallReadout+=' Interior spans follow the fitted spline between compatible tangents. Spans over 5 m require overlapping range support from distinct observations. Interpolated spans do not constrain poses.';
  return protocol;
}
function usesUpperWmp(input) {
  return input.rightMethod==='wmp' && input.upperMapRevision==='upper-map-speed-fit-20261208' &&
    ['upper','upper-random','upper-straight'].includes(wallConfiguration(input)) && [3,10].includes(input.vehicles);
}
function usesWideMap(input) {
  return !!input.wideFitRevision && input.wideFitRevision===wideFitRevision && [3,10].includes(input.vehicles);
}
function usesTemporalGat(input) {
  if(usesWideMap(input))return isGatMethod(input.rightMethod);
  return input.upperMapRevision==='upper-map-speed-fit-20261208' && ['upper','upper-random','upper-straight'].includes(wallConfiguration(input)) &&
    (input.vehicles===3 || input.vehicles===10) && isGatMethod(input.rightMethod);
}

export class EchoComparison {
  constructor(input,domain,side,stationaryCandidates) {
    // The two slot names are part of the saved-run schema. Each selected
    // method owns its own model state, even when both slots use the same ID.
    if(customComparison(input)){
      this.protocol=echoProtocol(input);this.side=side;
      this.lanes={};
      for(const slot of side?[side]:['echoSpline','guarded']){
        const lane=comparisonLane(input,slot);
        this.lanes[slot]=new EchoComparison(lane.input,domain,lane.side,stationaryCandidates);
      }
      return;
    }
    input={...input,rightMethod:canonicalRightMethod(input.rightMethod)};
    this.protocol=echoProtocol(input);this.side=side;
    this.slamInitialHeading=input.rightMethod==='spline-slam-range' && input.slamInitialHeading===true;
    this.temporalGat=usesTemporalGat(input);
    this.wideMap=usesWideMap(input)?wideMap:null;
    this.id=input.rightMethod; this.vehicles=input.vehicles; this.lastT=0;this.leftT=0;
    this.isSplineCnn=this.id==='spline-cnn-fast';
    // Every snapshot updates the measured tracks, including frames where the map is held.
    this.mapStride=this.protocol.guarded.mapUpdateStride??1;this.finalT=input.snapshots;
    this.leftDeviceChoice=computationDevice(input,'echoSpline');
    this.deviceChoice=side==='echoSpline'?this.leftDeviceChoice:computationDevice(input,this.id);
    this.echoBackend=this.deviceChoice.spline?'gpu':'cpu';
    const bounds=input.scene==='paper-upper' || input.scene==='layered' ? domain : undefined;
    const receiver=slamReceiverSettings(input);
    const reduced=reducedFit(input);
    const leftPolicy=calibrationFor(input,'echoSpline'),rightPolicy=reduced||isFreeSlam(input)||isGeometrySlam(input)||isDriveSlam(input)?null:calibrationFor(receiver,this.id);
    this.rightPolicy=rightPolicy;
    this.leftCorrection=side==='guarded'?null:createMapCorrection(leftPolicy,'echoSpline');
    this.rightCorrection=side==='echoSpline'?null:createMapCorrection(rightPolicy,this.id);
    const splineOptions={initializer:input.splineInitializer,upper:input.scene==='paper-upper',spacing:input.echoKnotM,support:input.echoSupportM,stationaryCandidates};
    if(side!=='guarded')this.spline=new EchoSpline({...splineOptions,side:leftPolicy?.side, support:leftPolicy?.reach??splineOptions.support});
    if(this.spline)configureKnownSpline(this.spline,knownSplineRecipe(input,'echoSpline'),input.sigmaD);
    this.compactCnn=knownSplineRecipe(input,this.id);
    if(side==='echoSpline')return;
    if(this.id==='vehicle-adaptive'){
      this.schedule=createSchedule(input);
      this.vehicleEstimator=new EchoComparison({...input,rightMethod:'wmp'},domain,'echoSpline',stationaryCandidates);
      return;
    }
    input=receiver;
    if(isFreeSlam(input)||isGeometrySlam(input)||isDriveSlam(input)){
      this.slamInitialHeading=false;
      this.rightCorrection=null;
      this.apMode=input.apMode;
      this.slamVariant=input.slamVariant;
      this.slam=isDriveSlam(input)?makeDriveSlam(input):this.apMode?makeApSlam(input):isGeometrySlam(input)?makeGeometrySlam(input):makeFreeSlam(input);
      return;
    }
    if(this.wideMap && input.slamVariant==='motion' && isSplineSlam(this.id)){
      this.slamInitialHeading=false;
      const revision=this.protocol.guarded.revision;
      const settings={vehicles:this.vehicles,rightMethod:this.id,snapshots:this.finalT};
      if(echoRegistrationRevisions.includes(revision))settings.echoRegistrationRevision=revision;
      this.slam=revision===wideFitRevision?makeWideMotion(settings):makeDirectMotion(settings);
      return;
    }
    if(input.directBank)throw new Error('Use Run comparison for local Direct models. The browser-only estimator cannot run this model.');
    const initializer=this.protocol.echoSpline.parameters.initializer;
    const learnedInitializer=initializer===previousSpatialInitializer?'common-tangent':initializer;
    this.currentSpatial=initializer===spatialInitializer;
    const learnedSupport=rightPolicy?.reach??(this.currentSpatial?input.echoSupportM:8);
    const wallMode=layeredSlamMode(input);
    if(usesUpperTrainedSlam(input) || wallMode){
      const direct=this.id==='spline-slam-range';
      const general=!!wallMode || upperSlamRevision(input)===generalForwardRevision;
      this.slamInitialHeading=direct && !general;
      const baseRevision=this.protocol.guarded.baseRevision??this.protocol.guarded.revision;
      const directRefit=baseRevision===nearDirectRevision;
      const closeFleet=baseRevision===nearEchoRevision;
      this.upperTrained={randomWallReadout:this.protocol.guarded.parameters.randomWallReadout ?? null,randomPoseReadout:this.protocol.guarded.parameters.randomPoseReadoutRevision === randomPoseReadoutRevision,denseEchoRecovery:this.protocol.guarded.parameters.denseInitialEchoRecovery,direct,general,wallMode,directRefit,closeFleet,independentMotionFit:usesIndependentPoseRevision(this.protocol.guarded.revision),temporalRangeFit:usesTemporalRangeFit(this.protocol.guarded.revision),jointRangeFit:direct && this.protocol.guarded.revision===independentPoseRevision,spaced:closeFleet||directRefit||baseRevision===upperEstimatorRevision,refitted:baseRevision===previousUpperEstimatorRevision,independent:usesUpperRouteModel(input.routeRevision??input.slamRouteModel),forward:upperSlamRevision(input)===upperForwardRevision,vehicles:this.vehicles,sigmaD:input.sigmaD,finalT:this.finalT};
    }else if(isSplineSlam(this.id)){
      const direct=this.id==='spline-slam-range';
      this.slam=new JointRangeRecovery({...recoveryMapPolicy({direct}),direct,forwardOnly:input.slamForwardOnly===true,exitFrame:(input.driveFromEntrance || input.exitPriorFrame===100)?100:undefined,vehicles:input.vehicles,slamInitialHeading:this.slamInitialHeading,
        poseEstimator:createRecoveryPose({direct,vehicles:input.vehicles,sigmaD:input.sigmaD}),
        reportRefinement:direct?undefined:new ReportRefinement({vehicles:input.vehicles,sigmaD:input.sigmaD}),
        initializer:learnedInitializer,spacing:input.echoKnotM,support:input.echoSupportM,stationaryCandidates,
        mapStride:this.mapStride,finalT:input.snapshots,sigmaD:input.sigmaD,poseSteps:this.protocol.guarded.parameters.poseSteps});
    }
    this.pairMethod=rightMethods[this.id]?.pairSelector;
    this.upperPairSettings=this.pairMethod ? upperPairRecipe(input,this.id) : null;
    if(this.pairMethod){
      this.pairEstimator=new EchoComparison({...input,echoFitRevision:undefined,mapCalibration:undefined,echoSupportM:rightPolicy?.reach??input.echoSupportM,rightMethod:'wmp',echoBackend:this.echoBackend},domain,'echoSpline',stationaryCandidates);
      this.pairEstimator.spline.side=rightPolicy?.side;
      if(reduced){
        configureKnownSpline(this.pairEstimator.spline,reduced,input.sigmaD);
        this.pairEstimator.spline.contactCache=new WeakMap();
      }
    }
    if(this.isSplineCnn)this.fixedSpline=!this.compactCnn && this.spline && this.spline.initializer===learnedInitializer && this.leftDeviceChoice.spline===this.deviceChoice.spline && (input.echoKnotM??2)===2 && this.spline.fixedSupport===(learnedSupport??null) && this.spline.side===rightPolicy?.side && !rightPolicy?.reach
      ? this.spline : new EchoSpline({...splineOptions,side:rightPolicy?.side,fitAmbiguous:!!rightPolicy?.reach,initializer:learnedInitializer,spacing:2,support:learnedSupport});
    if(this.fixedSpline)configureKnownSpline(this.fixedSpline,this.compactCnn,input.sigmaD);
    if(this.id==='wmp'){
      // PSPT validates its solver options. Audit fields in the reported protocol
      // belong to the outer selection step.
      const {parameters,refinement,clustering}=baseProtocol(input).guarded;
      const options={refinement,clustering,domain:bounds,...parameters};
      if(usesUpperWmp(input)){
        this.wmp=new UpperWallTracker(options,input.sigmaD);
        this.patchEvidence=new UpperPatchEvidence();
      }else{
        this.wmp=new PSPT(options,{densityOnly:true});
        if(this.wideMap)this.patchEvidence=new UpperPatchEvidence();
      }
      this.evidence=new GapRangeEvidence(input.sigmaD);
    }
  }
  async loadModel({useGpu=false}={}){
    if(this.lanes){
      await Promise.all(Object.values(this.lanes).map(lane=>lane.loadModel({useGpu})));
      return;
    }
    if(useGpu && this.leftDeviceChoice.spline && this.spline && !this.spline.grid.stationaryCandidates && !this.closed){
      this.splineGpuRequested=true;
      const gpu=await createSplineGpu();
      if(this.closed)gpu?.destroy();
      else this.splineGpu=gpu;
    }
    if(useGpu && this.echoBackend==='gpu' && this.fixedSpline && this.fixedSpline!==this.spline && !this.fixedSpline.grid.stationaryCandidates && !this.closed){
      const gpu=await createSplineGpu();
      if(this.closed)gpu?.destroy();else this.fixedSplineGpu=gpu;
    }
    if(this.side==='echoSpline' || this.closed)return;
    if(this.vehicleEstimator)return this.vehicleEstimator.loadModel({useGpu});
    if(this.upperTrained){
      this.slam??=await createUpperTrained(this.upperTrained);
      return;
    }
    if(this.pairEstimator){
      const {createPairSelector}=await import('./echo-pair-selection/selector.mjs?v=20261216-et5');
      if(this.closed)return;
      const compact=this.protocol.guarded.parameters?.pairFeatureCount===5;
      this.pairSelector=createPairSelector(this.pairMethod,this.vehicles,compact?'five':this.rightPolicy?.pairRefit?'wall100':this.currentSpatial);
      if(this.upperPairSettings){
        const {configureUpperPair}=await import('./echo-pair-selection/upper-map-policy.mjs?v=20261209-shared-compute&accuracy=dec8-fit-v2');
        if(this.closed)return;
        // Keep the spatial readout but do not let its older subset model replace the compact one.
        configureUpperPair(this,compact?{...this.upperPairSettings,arm:'base'}:this.upperPairSettings);
      }
      await this.pairEstimator.loadModel({useGpu});
      return;
    }
    if(this.isSplineCnn){
      [this.tree,this.cnn,this.cnnResidual]=await Promise.all([modelData('gbdt'),neuralRuntime(this.id,this.rightPolicy?.cnnHead),
        this.currentSpatial?modelData('cnn-spatial-residual'):null]);
      if(this.cnn.weights['start.weight'].shape[2]!==23)
        throw new Error('EchoSpline-CNN requires a 23-channel checkpoint');
      if(useGpu&&this.deviceChoice.neural&&!this.closed){
        this.cnn.gpu=createSplineCnnGpu(this.cnn);
        try{await this.cnn.gpu?.ready;}
        catch(error){this.gpuFallbackReason=error.message;this.cnn.gpu?.close();this.cnn.gpu=null;}
      }
      if(this.closed)this.cnn.gpu?.close();
    }
    else if(this.temporalGat){
      const {createTemporalGatGpr}=await import('./temporal-gat.mjs?v=20261213-wide-fit');
      if(this.closed)return;
      this.model=createTemporalGatGpr({rangeFit:this.id==='gat-range-fit',
        checkpoint:this.wideMap?.gat,parameters:this.wideMap?.settings[this.id]});
      this.rightCorrection=null;
      if(useGpu&&this.deviceChoice.neural)await this.model.useGpu();
    }
    else if(isGatMethod(this.id)){
      const head=this.rightPolicy;
      this.model=head && !head.weights ?
        await (await import('./gat-100m.mjs')).createGat100({vehicles:this.vehicles,rangeFit:this.id==='gat-range-fit',variant:head.choice,config:head.checkpointConfig??head.env,entrance:true}) :
        new GatGpr(await neuralRuntime('gat'),this.vehicles,{rangeFit:this.id==='gat-range-fit'});
      if(useGpu&&this.deviceChoice.neural&&!this.closed)await this.model.useGpu();
    }
    else if(this.id==='arc'){
      this.model=new EchoArcCNN(await neuralRuntime('arc'));
      this.useGpu=useGpu&&this.deviceChoice.neural;
      if(this.useGpu&&!this.closed)await this.model.enableGpu();
    }
  }
  deviceInfo(side=this.side){
    if(this.lanes)return this.lanes[side??'guarded'].deviceInfo();
    if(this.vehicleEstimator && side!=='echoSpline')return this.vehicleEstimator.deviceInfo();
    if(this.pairEstimator && side!=='echoSpline')return this.pairEstimator.deviceInfo();
    const left=side==='echoSpline';
    const spline=left?this.splineGpu:this.fixedSplineGpu??this.splineGpu;
    const neural=left?null:this.cnn?.gpu??this.model?.gpu;
    const gpu=neural??spline;
    return {requested:this.deviceChoice.requested,splineGpu:!!spline,
      neuralGpu:!!neural,densityGpu:false,
      adapter:gpu?.adapterInfo??null,
      ...(!left && isGatMethod(this.id)?{maxGraphRows:this.model?.maxGraphRows??0}:{}),
      fallbackReason:(left?this.splineFallbackReason:this.gpuFallbackReason??this.cnn?.gpuFallbackReason??this.model?.gpuFallbackReason)??null};
  }
  close(){
    this.closed=true;
    if(this.lanes)for(const lane of Object.values(this.lanes))lane.close();
    this.model?.close?.();
    this.vehicleEstimator?.close();
    this.pairEstimator?.close();
    if(this.cnn){this.cnn.closed=true;this.cnn.gpu?.close();}
    this.splineGpu?.destroy();
    this.fixedSplineGpu?.destroy();
  }
  async fitOnGpu(details,spline=this.spline,gpu=this.splineGpu){
    try{return await spline.estimateAsync(details,gpu);}
    catch(error){
      if(this.closed)throw error;
      this.gpuFallbackReason=error.message;
      if(spline===this.spline){this.splineFallbackReason=error.message;this.gpuCallsBeforeLoss=gpu.completedCalls;this.splineGpu=null;}
      else {this.fixedGpuCallsBeforeLoss=gpu.completedCalls;this.fixedSplineGpu=null;}
      gpu.destroy();
      // The observation has already been recorded. Refit this same prefix on the CPU.
      return spline.estimate(details);
    }
  }
  stepLeft(wire,details=false) {
    if(this.lanes)return this.stepSide('echoSpline',wire);
    if(!this.leftCorrection)return this.rawLeft(wire,details);
    const start=performance.now();
    this.leftCorrection.observe(wire);
    const map=this.rawLeft(wire,details),finish=m=>({...this.leftCorrection.apply(m),ms:performance.now()-start});
    return map?.then?map.then(finish):finish(map);
  }
  rawLeft(wire,details=false) {
    const start=performance.now();
    wire=validateMeasuredSnapshot(wire);
    if(wire.t!==this.leftT+1)throw new RangeError('Snapshots must be consecutive from t=1');
    const gpu=this.splineGpu;
    this.spline.observe(wire);this.leftT=wire.t;
    if(gpu){
      const before=gpu.completedCalls;
      return this.fitOnGpu(details).then(fit=>{
        const gpuCalls=gpu.completedCalls,gpuCallsThisStep=gpuCalls-before;
        return {...fit,candidates:[],ms:performance.now()-start,
          backend:this.splineGpu && gpuCallsThisStep?'WebGPU + CPU':'CPU',gpuCalls,gpuCallsThisStep,
          gpuAdapter:Object.values(gpu.adapterInfo).filter(Boolean).join(' ')};
      });
    }
    const fit=this.spline.estimate(details);
    return {...fit,candidates:[],ms:performance.now()-start,
      ...(this.splineGpuRequested||this.gpuCallsBeforeLoss!=null?{backend:'CPU',gpuCalls:this.gpuCallsBeforeLoss??0,gpuCallsThisStep:0}:{})};
  }
  patchRows(report) {
    const threshold=this.protocol.guarded.threshold;
    const rows=selectGuarded(this.wmp,report,threshold);
    return this.patchEvidence && !this.wmp.original?upperPatchRows(rows,this.patchEvidence,this.vehicles,threshold,this.wideMap?.wmp,this.wideMap?.settings.wmp):rows;
  }
  mapDue(t) {
    const warmup=this.protocol.guarded.warmupFrames??0;
    return t===this.finalT || t<=warmup || (t-Math.max(1,warmup))%this.mapStride===0;
  }
  stepRight(wire,sharedFit) {
    if(this.lanes)return this.stepSide('guarded',wire);
    const start=performance.now(),before=this.rightGpuCalls();
    if(wire.t!==this.lastT+1)throw new RangeError('Snapshots must be consecutive from t=1');
    if(this.vehicleEstimator){
      const choice=this.schedule(wire);
      const map=this.vehicleEstimator.stepLeft(choice.wire);
      this.lastT=wire.t;
      return map?.then?map.then(m=>withSelection(m,choice)):withSelection(map,choice);
    }
    this.rightCorrection?.observe(wire);
    let result;
    if(this.wmp){
      this.patchEvidence?.observe(wire);
      const rows=this.patchRows(this.wmp.step(wire));
      this.evidence.add(wire);result=wmpFrame(rows,start,true,this.evidence);
    }else{
      wire=this.slam?receiverWire(wire,this.id,this):validateMeasuredSnapshot(wire,undefined,this.id);
      if(this.slam){
        result=this.slam.step(wire);
      }else if(this.pairEstimator){
        const filtered=this.pairSelector(wire);
        if(this.mapDue(wire.t)){
          const update=this.pairEstimator.stepLeft(filtered);
          const remember=map=>{this.heldCurves=map.curves;this.mapSnapshot=wire.t;return map;};
          result=update?.then?update.then(remember):remember(update);
        }else{
          this.pairEstimator.spline.observe(filtered);this.pairEstimator.leftT=wire.t;
          result={curves:this.heldCurves,candidates:[],mapSnapshot:this.mapSnapshot};
        }
      }else if(this.fixedSpline && !this.mapDue(wire.t)){
        // A shared fit already observed this snapshot on the left side.
        if(!sharedFit)this.fixedSpline.observe(wire);
        result={curves:this.heldCurves,candidates:[],mapSnapshot:this.mapSnapshot,...(this.heldReadout?{recoveryReadout:this.heldReadout}:{})};
      }else if(this.fixedSpline){
        let f=sharedFit;
        if(!f && this.fixedSplineGpu){
          this.fixedSpline.observe(wire);
          f=this.fitOnGpu(this.compactCnn?'compact':true,this.fixedSpline,this.fixedSplineGpu);
        }
        f??=this.fixedSpline.step(wire,this.compactCnn?'compact':true);
        const hold=map=>{this.heldCurves=map.curves;this.heldReadout=map.recoveryReadout;this.mapSnapshot=wire.t;return map;};
        const materialize=fit=>{const map=this.correctedMap(fit,wire.configs.length);return map?.then?map.then(hold):hold(map);};
        result=f?.then?f.then(materialize):materialize(f);
      }else if(isGatMethod(this.id)&&this.model.gpu){
        result=this.model.stepAsync(wire);
      }else if(this.useGpu){
        this.model.observe(wire);
        result=this.model.estimateAsync().then(map=>{
          const gpu=this.model.gpu;
          return {...map,
            ...(gpu?.network?{gpuMode:'resident',gpuReadbacks:gpu.completedReadbacks}:{}),
            ...(gpu?.compact?{gpuCompact:true,gpuInputBytes:gpu.inputBytes,gpuOutputBytes:gpu.outputBytes,
              gpuOverflowReadbacks:gpu.overflowReadbacks}:{}),
            gpuAdapter:gpu?Object.values(gpu.adapterInfo).filter(Boolean).join(' '):''};
        });
      }else result=this.model.step(wire);
    }
    this.lastT=wire.t;
    const finish=map=>{
      const calls=this.rightGpuCalls(),gpuCallsThisStep=calls-before;
      const compactOrHeld=this.compactCnn && (map.recoveryReadout!=='multiscale' || map.mapSnapshot!=null);
      const plainCpu=compactOrHeld || this.temporalGat;
      return {...(this.rightCorrection?.apply(map)??map),ms:performance.now()-start,
        ...(this.pairEstimator?{selectedPairCount:this.pairSelector.selectedCount,availablePairCount:wire.configs.length}:{}),
        ...(!this.pairEstimator && (['spline-cnn-fast','arc'].includes(this.id)||calls||this.deviceChoice.requested==='gpu')?{
          backend:gpuCallsThisStep?'WebGPU + CPU':plainCpu?'CPU':isGatMethod(this.id)||['spline-cnn-fast','arc'].includes(this.id)?'CPU WASM':'CPU',
          gpuCalls:calls,gpuCallsThisStep}: {})};
    };
    return result?.then?result.then(finish):finish(result);
  }
  rightGpuCalls(){
    return (this.cnn?.gpu?.completedCalls??this.cnn?.gpuCallsBeforeLoss??0)+
      (this.model?.gpu?.completedCalls??this.model?.gpuCallsBeforeLoss??0)+
      (this.fixedSplineGpu?.completedCalls??this.fixedGpuCallsBeforeLoss??0);
  }
  correctedMap(result,pairCount) {
    if(this.compactCnn && (!result.fit || !this.fixedSpline.echoMultiplicity.multiple)){
      return {...compactWall(result,this.compactCnn.head),recoveryReadout:'compact'};
    }
    if(result.sideFits){
      const maps=result.sideFits.map(f=>this.correctedMap(f,pairCount));
      const join=parts=>({curves:parts.flatMap(p=>p.curves),candidates:[]});
      return maps.some(m=>m?.then)?Promise.all(maps).then(join):join(maps);
    }
    if(!result.fit)return {curves:result.curves??[],candidates:[]};
    const weight=this.protocol.guarded.residualWeight??1;
    if(weight===0 && result.curves)return {curves:result.curves,candidates:[]};
    let fit=result.fit;
    const flip=fit.sign<0;
    if(flip){
      // Express the selected lower wall in the upper-wall coordinates used in training.
      fit={...fit,heights:fit.heights.map(y=>-y),prior:fit.prior.map(y=>-y),
        points:fit.points.map(([x,y,slope])=>[x,-y,-slope]),matches:fit.matches.map(m=>({...m,g:-m.g}))};
    }
    // The full readout clips the wall to the historical CNN contact support.
    // Support affects emitted segments only. The left side may share the fit with a wider mask.
    const support=(this.compactCnn?this.rightPolicy?.reach:undefined)??fit.support??this.fixedSpline.grid.support;
    // The frozen CNN expects its original 8 m input neighbourhood. Report only physically supported samples.
    const rows=this.cnnResidual?new Array(fit.x.length):null;
    const curves=correctFit(fit,this.tree,pairCount,rows?Math.max(8,support):support,rows);
    if(!curves.length)return {curves,candidates:[]};
    const extra=this.cnn.weights['start.weight'].shape[2]>11?this.fixedSpline.cnnPoints(result.fit.sign):null;
    const evidence=extra?{points:flip?extra.map(points=>points.map(([x,y,s])=>[x,-y,-s])):extra,
      links:pairCount,sign:flip?-1:1}:undefined;
    const map=({base})=>{
      const corrected=[];
      const offset=k=>Number.isFinite(base[k])?base[k]-fit.heights[k]:0;
      for(const line of curves){
        let segment=[];
        for(const [x] of line){
          const k=Math.round((x-fit.x[0])/.2);
          if(rows && fit.near[k]>support){
            if(segment.length>1)corrected.push(segment);
            segment=[];continue;
          }
          let y=base[k];
          if(rows){
            const l=Math.max(0,k-1),r=Math.min(base.length-1,k+1);
            const slope=(offset(r)-offset(l))/Math.max(1e-6,fit.x[r]-fit.x[l]);
            y+=residualValue(this.cnnResidual,Float32Array.from([...rows[k],offset(k),slope]));
          }
          if(weight!==1)y=fit.heights[k]+weight*(y-fit.heights[k]);
          if(!Number.isFinite(y))throw new Error('EchoSpline-CNN lost a supported wall sample');
          segment.push([x,flip?-y:y]);
        }
        if(segment.length>1)corrected.push(segment);
      }
      return {curves:corrected,candidates:[],...(this.compactCnn?{recoveryReadout:'multiscale'}:{})};
    };
    const proposal=splineCnnProposal(this.cnn,fit,curves,evidence);
    return proposal?.then?proposal.then(map):map(proposal);
  }
  stepSide(side,wire) {
    if(this.lanes){
      const lane=this.lanes[side];
      const method=lane.side==='echoSpline'?undefined:lane.id;
      return lane.stepSide(lane.side,receiverWire(wire,method,lane));
    }
    if(side==='echoSpline')return this.stepLeft(wire);
    const result=this.stepRight(wire);
    if(isGatMethod(this.id)){
      const finish=map=>({...map,stageTotalsMs:{gat:this.model.gatMs,gpr:this.model.gprMs}});
      return result?.then?result.then(finish):finish(result);
    }
    return result;
  }
  step(wire) {
    if(this.lanes){
      const left=this.stepLeft(wire),right=this.stepRight(wire);
      return left?.then || right?.then ? Promise.all([left,right]).then(([echoSpline,guarded])=>({echoSpline,guarded}))
        : {echoSpline:left,guarded:right};
    }
    const shared=this.fixedSpline===this.spline;
    const finish=echoSpline=>{
      const guarded=this.stepRight(wire,shared?echoSpline:undefined);
      if(shared){delete echoSpline.fit;delete echoSpline.sideFits;}
      // Shared prefix work belongs to the left result; right timing/counters remain incremental.
      const join=result=>({echoSpline,guarded:result,...(shared&&(echoSpline.gpuCallsThisStep??0)>0?{sharedPrefix:{
        owner:'echoSpline',backend:echoSpline.backend??'CPU',ownerMs:echoSpline.ms,
        reusedGpuCallsThisStep:echoSpline.gpuCallsThisStep??0,reusedGpuCallsTotal:echoSpline.gpuCalls??0,
        includedInRightMs:false,includedInRightGpuCalls:false}}:{})});
      return guarded?.then?guarded.then(join):join(guarded);
    };
    const left=this.stepLeft(wire,shared);
    return left instanceof Promise?left.then(finish):finish(left);
  }
}

// Final-only runs consume every measured snapshot in order, then materialize each wall once.
export async function estimateFinalMaps(input,domain,wires,stationaryCandidates) {
  if(!Array.isArray(wires) || !wires.length || wires.some((wire,i)=>wire.t!==i+1))
    throw new RangeError('Expected nonempty consecutive snapshots from t=1');
  if(customComparison(input)){
    const last=async slot=>{
      const lane=comparisonLane(input,slot);
      const maps=await finalMaps(lane.input,domain,wires,stationaryCandidates,lane.side);
      return maps[lane.side];
    };
    return {echoSpline:await last('echoSpline'),guarded:await last('guarded')};
  }
  return finalMaps(input,domain,wires,stationaryCandidates);
}

async function finalMaps(input,domain,wires,stationaryCandidates,side) {
  if(input.rightMethod==='vehicle-adaptive'){
    // The shared simulation bank also serves the reference. Project the schedule
    // before the ordinary validation, calibration and fitting pass reads ranges.
    const base={...input,rightMethod:'wmp'};
    const result=side==='guarded'?{}:await finalMaps(base,domain,wires,stationaryCandidates,'echoSpline');
    if(side==='echoSpline')return result;
    const select=createSchedule(input);
    let last;
    const subset=wires.map(w=>(last=select(w)).wire);
    const {echoSpline}=await finalMaps(base,domain,subset,stationaryCandidates,'echoSpline');
    return {...result,guarded:withSelection(echoSpline,last)};
  }
  const estimator=new EchoComparison({...input,snapshots:wires.length},domain,side,stationaryCandidates);
  try{
    await estimator.loadModel({useGpu:!!globalThis.navigator?.gpu});
    const shared=!!estimator.spline && estimator.fixedSpline===estimator.spline;
    let slamFinal;
    for(const snapshot of wires){
      const wire=validateMeasuredSnapshot(snapshot);
      estimator.leftCorrection?.observe(wire);estimator.rightCorrection?.observe(wire);
      estimator.spline?.observe({t:wire.t,configs:wire.configs});
      if(side==='echoSpline')continue;
      if(estimator.wmp){
        estimator.patchEvidence?.observe(wire);
        estimator.wmp.observe(wire);
        estimator.evidence.add(wire);
      }else if(estimator.slam){
        slamFinal=estimator.slam.step(receiverWire(snapshot,estimator.id,estimator));
      }else if(estimator.pairEstimator){
        const selected=estimator.pairSelector(wire);
        estimator.pairEstimator.spline.observe(selected);
      }else if(estimator.fixedSpline){
        if(!shared)estimator.fixedSpline.observe(wire);
      }else if(isGatMethod(estimator.id)&&estimator.model.gpu)await estimator.model.observeAsync(wire);
      else estimator.model.observe(wire);
    }
    const fit=estimator.splineGpu?await estimator.fitOnGpu(shared):estimator.spline?.estimate(shared);
    if(side==='echoSpline')return {echoSpline:{...(estimator.leftCorrection?.apply(fit)??fit),candidates:[]}};
    let guarded;
    if(estimator.wmp){
      const rows=estimator.patchRows(estimator.wmp.report());
      guarded=wmpFrame(rows,performance.now(),true,estimator.evidence);
      delete guarded.ms;
    }else if(estimator.slam){
      guarded=slamFinal;
    }else if(estimator.pairEstimator){
      const pair=estimator.pairEstimator;
      guarded=pair.splineGpu?await pair.fitOnGpu(false):pair.spline.estimate();
      guarded={...guarded,candidates:[],selectedPairCount:estimator.pairSelector.selectedCount,availablePairCount:wires.at(-1).configs.length};
    }else if(estimator.fixedSpline){
      const fixedFit=shared?fit:estimator.fixedSplineGpu?
        await estimator.fitOnGpu(true,estimator.fixedSpline,estimator.fixedSplineGpu):estimator.fixedSpline.estimate(true);
      guarded=await estimator.correctedMap(fixedFit,wires.at(-1).configs.length);
    }else guarded=estimator.useGpu?await estimator.model.estimateAsync():estimator.model.estimate();
    const {fit:internalFit,sideFits,...echoSpline}=estimator.leftCorrection?.apply(fit)??fit??{};
    return {echoSpline:{...echoSpline,candidates:[]},guarded:estimator.rightCorrection?.apply(guarded)??guarded};
  }finally{estimator.close();}
}
