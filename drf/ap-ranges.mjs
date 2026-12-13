import {createRng} from './rng.mjs';

export const fixedAPs=[[0,-40],[100,-40]];

// Simulated sensor only. One noisy one-way range per distinct edge (m).
// Held cars retain wall echoes. No duplicate samples or positions on the wire.
// O(N A) time and storage for A anchors, IDs 0..N-1 or -1, -2 for fixed APs.
export function measureAP(mode,stopped,poses,t,seed,sigmaD){
  if(t===1)return {stopped:[],ranges:[]};
  const mobile=mode==='mobile';
  const anchors=mobile?stopped:mode==='fixed1'?[-1]:mode==='fixed2'?[-1,-2]:null;
  if(!anchors)throw new RangeError('Missing AP schedule or unknown AP mode');
  const ranges=[],held=new Set(stopped);
  for(const j of anchors){
    const [a,b]=mobile?poses[j]:fixedAPs[-1-j];
    for(const [i,[x,y]] of poses.entries()){
      if(i===j||held.has(i)&&i>j)continue;
      const noise=mobile?createRng(seed,'direct-range',t,Math.min(i,j)+1,Math.max(i,j)+1)
        :createRng(seed,'ap',i,t,-1-j);
      ranges.push([i,j,Math.hypot(x-a,y-b)+sigmaD*noise.normal()]);
    }
  }
  return {stopped:mobile?stopped.slice():[],ranges};
}
