import {createRng} from './rng.mjs';

// Surveyed fixed sites [K][2] in metres. Layouts stay constant throughout a run.
export const apLayouts={
  fixed1:[[0,-40]],
  fixed2:[[0,-40],[100,-40]],
  compact2:[[0,-20],[0,0]],
  entry2:[[-5,5],[0,-40]],
  entry4:[[-10,5],[-5,-40],[0,-40],[0,5]],
  entry6:[[-10,-40],[-10,0],[-10,5],[-5,-40],[-5,5],[0,-40]],
  entry12:[[-10,-40],[-10,0],[-10,5],[-5,-40],[-5,-35],[-5,0],[-5,5],[0,-40],[0,-35],[0,-30],[0,0],[0,5]],
  site2:[[5,-40],[90,-40]],
  site4:[[0,5],[20,-40],[85,-40],[100,5]],
  site6:[[0,-40],[20,-40],[40,-40],[60,-40],[80,-40],[100,-40]],
  site12:[[0,-40],[10,-40],[20,-40],[25,-40],[35,-40],[45,-40],[55,-40],[65,-40],[75,-40],[80,-40],[90,-40],[100,-40]]
};

export function apLabel(mode){
  if(mode==='fixed1')return '1 fixed AP';
  if(mode==='fixed2')return '2 fixed APs';
  if(mode==='compact2')return 'Narrow entrance · 2 APs';
  const count=apLayouts[mode].length;
  return (mode.startsWith('entry')?'Entrance':'Distributed')+' · '+count+' APs';
}

// Sensor only. One noisy range per car/site at t > 1. The same noise draw
// follows each AP slot across layouts. IDs -1 through -K identify sites.
// No AP echoes or transmitted vehicle coordinates. O(N K) time and storage.
export function measureAP(anchors,poses,t,seed,sigmaD){
  const ranges=[];
  if(t>1)for(const [k,[a,b]] of anchors.entries()){
    for(const [i,[x,y]] of poses.entries()){
      const noise=createRng(seed,'ap',i,t,k).normal();
      ranges.push([i,-1-k,Math.hypot(x-a,y-b)+sigmaD*noise]);
    }
  }
  return {ranges};
}
