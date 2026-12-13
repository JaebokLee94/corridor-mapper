import {receiver,columns,edgesOf,ellipses} from './omit.mjs';
import {calibrate} from './predict.mjs';
import {grid} from '../random-field/features.mjs';
import {applyFusion} from './transport.mjs';

// Input t: current ranges, preliminary curve and unmodified incumbent output.
// Store issued poses and first positive reflections for one map linearization
// per refresh. O(T*(N+E)) storage in addition to the running ellipse maps.
export function createOmitUpdate(n,direct,model){
  // The three-car echo-only receiver keeps the original drift trajectory.
  const preserve=!direct && n===3;
  const state=receiver(n,preserve?'off':'omit'),predict=calibrate(model),rows=[];
  let last;
  return (wire,base,preliminary,refresh)=>{
    const p=base.estimatedPoses,edges=edgesOf(n,wire.configs);
    const corrected=state.update(p,edges,wire.t,ellipses(p,edges));
    const estimatedPoses=preserve?p:corrected;
    rows.push({poses:estimatedPoses,edges:edges.map(e=>[...e,1])});
    if(!base.curves.length)last=undefined;
    if(refresh){
      const dy=predict(columns(state,rows,base.curves,grid(preliminary),direct));
      last={curves:applyFusion(base.curves,dy)};
      for(const key of ['supportedCurves','interpolatedCurves']){
        if(base[key])last[key]=base[key]===base.curves?last.curves:applyFusion(base[key],dy);
      }
    }
    return {...base,...last,estimatedPoses};
  };
}
