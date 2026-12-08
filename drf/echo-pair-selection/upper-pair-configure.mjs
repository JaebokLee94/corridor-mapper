import {TangentEvidence,adjustCurves} from '../map-calibration.mjs';
import {createUpperPairSelector} from './upper-selector.mjs?v=20261208-upper-map-speed';
import {options} from './upper-pair-options.mjs?v=20261208-upper-map-speed';
import {distinctEchoes} from './upper-pair-thin.mjs?v=20261208-upper-map-speed';

// Called after the historical selector has been constructed, before the first measurement.
// Explicit user-specified knot spacing/support take precedence over the fitted defaults.
export function configureReducedPair(estimator,policy,weights,{echoKnotM,echoSupportM}={}) {
  if(!policy)return;
  const spline=estimator.pairEstimator.spline;
  if(!echoKnotM && policy.spacing)spline.grid.spacing=policy.spacing;
  if(!echoSupportM && policy.reach){spline.fixedSupport=policy.reach;spline.grid.support=policy.reach;}
  if(policy.arm!=='base')estimator.pairSelector=createUpperPairSelector(estimator.pairMethod,estimator.vehicles,options[policy.arm]);
  const evidence=policy.kind==='evidence'?new TangentEvidence():null;
  if(evidence || policy.merge){
    const source=estimator.pairSelector;
    function select(wire){
      const selected=distinctEchoes(source(wire),policy.merge);evidence?.observe(selected);
      select.selectedPairs=source.selectedPairs;select.selectedCount=source.selectedCount;select.lastChoice=source.lastChoice;return selected;
    }
    estimator.pairSelector=select;
  }
  if(policy.kind==='none')return;
  const coeff=weights[policy.kind].map(w=>policy.gain*w);
  const old=estimator.rightCorrection;let previous,corrected;
  estimator.rightCorrection={observe(wire){old?.observe(wire);},apply(map){
    const base=old?.apply(map)??map;
    if(!base.curves)return base;
    if(base.curves!==previous){previous=base.curves;corrected=adjustCurves(previous,evidence,coeff);}
    return {...base,curves:corrected};
  }};
}
