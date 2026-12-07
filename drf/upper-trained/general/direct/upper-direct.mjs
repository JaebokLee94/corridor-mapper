// Direct mode receives V1's initial position once and only the current bistatic and
// inter-vehicle ranges. No course measurement is read. Geometry and the three temporal
// nets are causal; the wall readout and range inverse use the reported world positions.
import {DirectFeatures} from '../../forward/direct/rates.mjs?v=20261207-general';
import {Motion} from '../../direct/runtime.mjs?v=20261207-forward';
import {UpperWallReadout} from '../../direct/upper-wall.mjs?v=20261207-forward';
import m0 from './motion-512-68.mjs';
import m1 from './region-512-91.mjs';
import m2 from './region-512-314.mjs';
import wallWeights from './regional.mjs';
import config from './config.mjs';
import {ForwardRangeFilter} from './geometry.mjs';
import {EchoMotion} from './echo-motion.mjs';
import {scanShift} from './scan-registration.mjs';
import {ReflectedWall} from './reflected-wall.mjs';

const models=[m0,m1,m2];
function canonical(rows) {
  return rows.map(({i,j,...value})=>({i:Math.min(i,j),j:Math.max(i,j),...value})).sort((a,b)=>a.i-b.i || a.j-b.j);
}

export function createRecovery({vehicles:n,sigmaD=.4,finalT=100}) {
  const cfg=config[n];
  if(!cfg) throw new RangeError('General Direct supports fleets of 3 or 10.');
  let feat,heads,anchor,filter,wall,baseMap=[],curves=[],heard=false,time=0;
  const echoMotion=new EchoMotion(cfg.motion),inverse=cfg.polish?new ReflectedWall():null;
  return {step(wire){
    const t=wire.t;if(t!==time+1||t>finalT)throw new RangeError('Expected next in-horizon Direct packet');
    if(t===1){
      if(!Array.isArray(wire.slamAnchorStart)||wire.slamAnchorStart.length!==2||!wire.slamAnchorStart.every(Number.isFinite))
        throw new RangeError('A finite V1 initial position is required.');
      anchor=wire.slamAnchorStart.slice();feat=new DirectFeatures(n,anchor,0);heads=models.map(model=>new Motion(model,n));
      filter=new ForwardRangeFilter(anchor,n,sigmaD,cfg);wall=new UpperWallReadout(anchor,wallWeights);
    }
    const configs=canonical(wire.configs??[]),ranges=canonical(wire.slamDirectRanges??[]);
    const x=feat.step({t,configs,slamDirectRanges:ranges}).x,proposals=heads.map(net=>net.step(x,anchor));
    const raw=proposals[0].map((p,i)=>p.map((_,j)=>proposals.reduce((s,all)=>s+all[i][j],0)/proposals.length));
    const edges=Array.from({length:n},()=>Array.from({length:n},()=>[0,0,0]));
    for(const {i,j,paths} of configs){
      const z=paths.map(p=>p.dHat).filter(v=>v>0&&Number.isFinite(v)).sort((a,b)=>a-b);
      if(z.length){edges[i-1][j-1]=edges[j-1][i-1]=[z[0],z[1]??z[0],z.length];heard=true;}
    }
    const shift=t>=6?scanShift(raw,edges,baseMap,cfg.scan):[0,0];
    shift[1]+=echoMotion.correction(raw,edges);
    const estimatedPoses=filter.step(raw,ranges,shift);
    echoMotion.commit(estimatedPoses);wall.observe(estimatedPoses,edges);inverse?.observe(estimatedPoses,edges);
    if(heard&&(t===1||t===finalT||t>=5&&(t-5)%8===0)){
      baseMap=wall.curves();
      curves=inverse?inverse.refine(baseMap,cfg.polish):baseMap;
    }
    time=t;return {estimatedPoses,curves};
  }};
}
