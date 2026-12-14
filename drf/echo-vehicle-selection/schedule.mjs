import {createVehicleSelector} from './index.mjs';
import {supportsVehicleSelection} from '../right-methods.mjs?v=20261214-recover&vehicle=1&geom=2';

// The simulator keeps a common reference bank for the field and the other map.
// Read only position beacons before selecting, then deliver the ten scheduled
// links in the same order as the physical generator. IDs on the wire start at 1.
// Input: a complete unordered 10-vehicle frame. Output: a private sparse frame
// header, selected IDs and elapsed ms. O(V²) indexing, no range array copies.
export function createSchedule(input){
  if(!supportsVehicleSelection(input))throw new RangeError('EchoSpline-Adaptive needs an upper wall and 10 vehicles.');
  const policy=createVehicleSelector(input);
  return ({t,configs})=>{
    const start=performance.now();
    const xy=Array(10),byPair=Array(100);
    if(configs.length!==45)throw new RangeError('Expected 45 candidate links');
    for(const c of configs){
      const i=c.i-1,j=c.j-1;
      if(!Number.isInteger(i)||!Number.isInteger(j)||i<0||j>=10||i>=j||byPair[10*i+j])
        throw new RangeError('Expected unique vehicle links with 1 ≤ i < j ≤ 10');
      xy[i]??=c.pHat_i;xy[j]??=c.pHat_j;
      byPair[10*i+j]=c;
    }
    const ids=policy.select(t,xy).sort((a,b)=>a-b);
    const wire={t,configs:[]};
    for(let a=0;a<5;a++)for(let b=a+1;b<5;b++)wire.configs.push(byPair[10*ids[a]+ids[b]]);
    policy.observe(wire);
    return {wire,selectedVehicles:ids.map(i=>i+1),selectionMs:performance.now()-start};
  };
}

// Shared by the live map and the isolated device benchmark. Only selected
// observations cross the worker boundary, and selection time is counted once.
export function adaptiveClient(input,domain,createMethod){
  const select=createSchedule(input);
  const client=createMethod('echoSpline',{...input,rightMethod:'wmp'},domain);
  return {ready:client.ready,close:()=>client.close(),async step(snapshot,limit){
    const choice=select(snapshot);
    return withSelection(await client.step(choice.wire,limit),choice);
  }};
}

export function withSelection(map,{selectedVehicles,selectionMs}){
  return {...map,selectedVehicles,selectedPairCount:10,availablePairCount:45,
    ...(Number.isFinite(map.ms)?{selectionMs,ms:map.ms+selectionMs}:{})};
}
