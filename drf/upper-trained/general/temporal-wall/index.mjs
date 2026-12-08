const profiles={"echo:upper:3":"peak:0.7","echo:random:3":"peak:0.7"};
export async function createTemporalWall({vehicles,wallMode,direct}) {
  const mode=direct?'direct':'echo', key=[mode,wallMode,vehicles].join(':');
  if (profiles[key]) {
    const [rule,mix]=profiles[key].split(':');
    const {profileReadout}=await import('./wall-readout.mjs');
    let weights;
    if (mode==='echo' && rule!=='top') weights=(await import('./echo-weights.mjs')).default;
    return profileReadout(vehicles,weights,{rule,blend:Number(mix)});
  }
  const {createWallReadout}=await import('./spatial/readout.mjs?v=20261208-upper-map-speed');
  return createWallReadout({vehicles,wallMode,direct});
}
