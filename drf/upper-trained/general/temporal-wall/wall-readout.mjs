// When a supported wall revision arrives, fuse its geometry with observed upper ellipse arcs.
// Retain the reference on held frames so the renderer and worker skip redundant map transfers.
import {LearnedProfile} from './readout.mjs';
export function profileReadout(vehicles,weights,policy) {
  const mapper=new LearnedProfile(vehicles,weights,policy);
  let previous,output;
  return {step(wire,report){
    if(report.estimatedPoses?.every(p=>p?.every(Number.isFinite)))mapper.observe(wire,report.estimatedPoses);
    if(report.curves!==previous){
      previous=report.curves;
      const curves=mapper.curves(previous);
      const gaps=report.interpolatedCurves??[];
      const supported=[],interpolated=[];
      for(const line of curves){
        let section;
        for(let i=1;i<line.length;i++){
          const x=(line[i-1][0]+line[i][0])/2;
          const bucket=gaps.some(g=>g[0][0]<=x&&x<=g.at(-1)[0])?interpolated:supported;
          if(!section || section.bucket!==bucket){section={bucket,line:[line[i-1]]};bucket.push(section.line);}
          section.line.push(line[i]);
        }
      }
      output={curves,supportedCurves:interpolated.length?supported:curves,interpolatedCurves:interpolated};
    }
    return {...report,...output};
  }};
}
