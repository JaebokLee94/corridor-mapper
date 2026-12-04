import {CooperativeFilter} from './cooperative-filter.mjs';
import {ellipses,clusterMap} from './ellipse-clusters.mjs';

const observedOptions={band:.55,radius:2.5,prior:.9,pseudo:3};
function equalMap(a,b){
  return a===b || (a?.length===b.length && a.every((line,i)=>
    line.length===b[i].length && line.every(([x,y],j)=>x===b[i][j][0] && y===b[i][j][1])));
}
/** Conditional world-frame pose[N,2] and wall polylines. The range update
 * uses the previous base wall. The bounded 34-scan ellipse history adjusts
 * reported No Direct wall heights. */
export class ReportRefinement {
  constructor({vehicles,sigmaD=.4}){
    this.info=new CooperativeFilter({vehicles,sigmaD,echo:.15,motion:.35,velocity:.65});
    this.scans=[];
  }

  step(wire,base){
    const heard=wire.configs.some(c=>c.paths.some(r=>r.dHat>0));
    const current=this.info.step(wire,base,heard);
    const poses=!heard&&this.previousPoses?this.previousPoses:current;
    this.previousPoses=poses;
    if((wire.t-1)%3===0){
      this.scans.push(ellipses(base.estimatedPoses,wire.configs));
      if(this.scans.length>34)this.scans.shift();
    }
    if(!equalMap(this.lastMap,base.curves)){
      this.lastMap=base.curves;
      this.curves=base.curves;
      if(base.curves.length){
        const clustered=clusterMap(base.curves,this.scans,observedOptions);
        this.curves=base.curves.map((line,i)=>line.map(([x,y],j)=>[x,y+.7*(clustered[i][j][1]-y)]));
      }
    }
    return {estimatedPoses:poses,curves:this.curves};
  }
}
