import test from 'node:test';
import assert from 'node:assert/strict';
import {TangentEvidence,mapFeatures,adjustCurves,calibrationFor,wall100Revision} from '../../drf/map-calibration.mjs';

// For foci (-3,0),(3,0) reflected in the horizontal wall y=4, the path
// is 10 m and its upper/lower horizontal contacts are exactly (0,±4).
test('measured ellipse votes have both analytic contacts and translate with the sensors',()=>{
  function bank(x,y){
    const e=new TangentEvidence();
    e.observe({configs:[{pHat_i:[x-3,y],pHat_j:[x+3,y],paths:[{dHat:10}]}]});
    return e;
  }
  const a=bank(0,0),b=bank(11,-7);
  for(const side of [-1,1]){
    const at=a.at(0,4*side,0);
    assert.deepEqual(at,b.at(11,-7+4*side,0));assert.equal(at[0],0);assert.equal(at[1],1);assert.ok(at[2]>0);
    assert.equal(Math.sign(a.at(0,4*side-1,0)[0]),1);
  }
});

test('the map correction keeps separate supports and uses no absolute location',()=>{
  const line=[[0,1],[1,3],[2,1],[3,0]],shifted=line.map(([x,y])=>[x+25,y-9]);
  assert.deepEqual(mapFeatures(line,null),mapFeatures(shifted,null));
  const raw=[line,[[10,0],[11,0]]],copy=structuredClone(raw),weights=[9,...Array(11).fill(0)];
  const corrected=adjustCurves(raw,null,weights);
  assert.deepEqual(raw,copy);assert.equal(corrected.length,2);
  for(let j=0;j<raw.length;j++)for(let i=0;i<raw[j].length;i++){
    const [x,y]=raw[j][i];assert.deepEqual(corrected[j][i],[x,y+2]);
  }
});


test('v3 upper routes share their fitted pair readout across fleets and preserve older curved replays',()=>{
  const base={mapCalibration:wall100Revision,scene:'layered',wallSide:'upper',vehicles:3};
  for(const id of ['pair-gbdt','pair-extra-trees']){
    const v3=calibrationFor({...base,routeRevision:'vehicle-paths-v3'},id);
    assert.ok(v3.upperRouteFit);
    assert.equal(calibrationFor({...base,route:'free',routeRevision:'vehicle-paths-v3',wallConfiguration:'upper-random'},id),null);
    for(const vehicles of [3,10])for(const route of [undefined,'random','straight']){
      const policy=calibrationFor({...base,vehicles,route,routeRevision:route==='straight'?undefined:'vehicle-paths-v3'},id);
      assert.equal(policy.reach,4);
      assert.deepEqual(policy.routeWeights,v3.routeWeights);
    }
    assert.equal(calibrationFor({...base,route:'random',routeRevision:'vehicle-paths-v2'},id).routeWeights,undefined);
    assert.equal(calibrationFor({...base,routeRevision:'vehicle-paths-v3',echoSupportM:3},id).reach,3);
  }
});
