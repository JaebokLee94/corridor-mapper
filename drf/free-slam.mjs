// No trajectory model or route parameters are passed to either solver.
// Each packet contains measured echo paths and, for Direct, inter-vehicle
// ranges. Survey coordinates are consumed once at the first snapshot.
import {RangeOnlySlam} from './slam-range-only.mjs?v=20261214-drive&geom=2&spans=1';
import {EchoOnlySlam} from './slam-echo-only.mjs?v=20261214-drive&geom=2&spans=1';
import {freeSlamRevision,freeSlamName} from './right-methods.mjs?v=20261214-drive&geom=2&spans=1';

const fit={priorSd:1.5,rangePriorSd:2,poseSteps:4,mapStride:5,motionMemory:0};
export function freeProtocol({rightMethod:id,wallSide='upper'}){
  const direct=id==='spline-slam-range';
  return {id,name:freeSlamName(id),revision:freeSlamRevision,curves:true,threshold:null,
    training:'None',mapUpdateStride:fit.mapStride,
    description:'Online range registration against the evolving wall map. Absolute drift can be unobservable.',
    parameters:{wallSide,useOdometry:false,useDirectRanges:direct,referenceVehicle:1,knownStartVehicles:direct?'reference-only':'all',
      knownInitialHeading:false,forwardOnly:false,poseInputs:direct?'anchor-echoes-and-direct-ranges':'starts-and-echoes',
      ...(direct?{knownStartVehicle:1,initialFrame:'V1 and local wall normal if available. Orientation and handedness remain ambiguous.',rangePriorSd:fit.rangePriorSd}:{}),
      poseUpdate:'Local reflected path fit with a quadratic continuity penalty'+(direct?' and measured pair distances':''),
      wallReadout:'Physical EchoSpline on estimated poses',poseSteps:fit.poseSteps,priorSd:fit.priorSd,motionMemory:fit.motionMemory}};
}
export function makeFreeSlam({vehicles,rightMethod,sigmaD,snapshots,wallSide='upper'},clearanceProposal){
  const Solver=rightMethod==='spline-slam-range'?RangeOnlySlam:EchoOnlySlam;
  return new Solver({...fit,clearanceProposal,vehicles,sigmaD,finalT:snapshots,upperGauge:wallSide!=='both',wallSide});
}
