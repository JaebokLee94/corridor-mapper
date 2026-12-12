import {EchoMultiplicity} from '../echo-multiplicity.mjs';
import {configureReducedPair} from './upper-pair-configure.mjs?v=20261209-shared-compute';
const readouts={"pair-ridge":{"evidence":[0.143687135787205,0.0011012615347915729,-0.011623932330102886,0.07353427608448986,0.08020658239574274,-0.006427634686725513,0.05469780239211864,-0.04148545009305356,0.0004549395675262368,-0.02120583436854889,0.034548292130122255,-0.15095827847829316]},"pair-gbdt":{"shape":[0.06183895986952063,0.010654935454832126,-0.018618517706870966,0.045896417867339084,0.04397745968778022,0.0,0.0,0.0,0.0,0.0,0.04415552177480149,-0.08980505415929099]},"pair-extra-trees":{"evidence":[0.0861353569351951,0.005891742048873075,-0.017844934881727337,0.04863353383947574,0.05997245907529952,-0.007212478675680145,0.0652102170618501,-0.04009171326491817,-0.004072845268133557,-0.01705108935017247,0.04579225773236208,-0.1062933344795136]}};
export function configureUpperPair(estimator,recipe){
  configureReducedPair(estimator,recipe,readouts[estimator.id],recipe);
}

// Keep both selectors' measured histories through a change of readout. Only
// the active spline is fitted; the other just appends the current observation.
// The GPU candidate search is stateless and is shared by both spline states.
export function configureAdaptiveUpperPair(estimator,recipe,reducedSpline) {
  const evidence=new EchoMultiplicity(recipe.sigmaD),inner=estimator.pairEstimator;
  const historical={spline:inner.spline,select:estimator.pairSelector,correction:estimator.rightCorrection};
  const reduced={id:estimator.id,vehicles:estimator.vehicles,pairMethod:estimator.pairMethod,
    pairEstimator:{spline:reducedSpline},pairSelector:historical.select,rightCorrection:historical.correction};
  configureUpperPair(reduced,recipe);
  let readout=historical.correction,name='historical';

  function select(wire){
    evidence.observe(wire);
    const oldWire=historical.select(wire),newWire=reduced.pairSelector(wire);
    const useOld=evidence.multiple;
    inner.spline=useOld?historical.spline:reducedSpline;
    if(useOld)reducedSpline.observe(newWire);
    else historical.spline.observe(oldWire);
    const active=useOld?historical.select:reduced.pairSelector;
    select.selectedPairs=active.selectedPairs;select.selectedCount=active.selectedCount;select.lastChoice=active.lastChoice;
    if(estimator.mapDue(wire.t)){
      readout=useOld?historical.correction:reduced.rightCorrection;
      name=useOld?'historical':'reduced';
    }
    return useOld?oldWire:newWire;
  }
  estimator.pairSelector=select;
  estimator.rightCorrection={
    observe(wire){historical.correction?.observe(wire);},
    apply(map){return {...(readout?.apply(map)??map),pairReadout:name};}
  };
}
