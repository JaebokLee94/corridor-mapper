import test from 'node:test';
import assert from 'node:assert/strict';
import {comparisonLane,experimentSettings,simulatorPageSettings} from '../../drf/experiment-settings.mjs';
import {driveSlamRevision,isDriveSlam,isGeometrySlam} from '../../drf/right-methods.mjs';
import {workerMethod} from '../../drf/method-client.mjs';
import {validateMeasuredSnapshot} from '../../drf/pspt.mjs';
import {withSlamMeasurements,receiverWire} from '../../drf/slam-measurements.mjs';

const method='drive-slam';
const base={scene:'layered',wallSide:'upper',route:'free',vehicles:3,snapshots:100,seed:43,sigmaD:.4,
  speedProfile:'variable',rightMethod:method};

test('drive workers receive the selected survey contract without route, speed profile or AP configuration',async()=>{
  for(const [rightMethod,slamVariant] of [['drive-slam','drive'],['drive-slam-survey','drive-survey']]){
    for(const [wallSide,route] of [['upper','free'],['upper','straight'],['upper','random'],['lower'],['both']]){
      const input=simulatorPageSettings({...base,wallSide,route,rightMethod,slamInitialHeading:true,slamForwardOnly:true});
      const replay=experimentSettings(input);
      assert(isDriveSlam(replay) && !isGeometrySlam(replay));
      assert.equal(replay.trajectory,simulatorPageSettings({...base,wallSide,route,rightMethod:'spline-slam-range',slamVariant:'geometry'}).trajectory);
      assert(!replay.slamForwardOnly && !replay.slamInitialHeading && !replay.directMotionRevision);
      let packet;
      const worker={postMessage(message){packet=message;this.onmessage({data:{type:'initialized'}});},terminate(){}};
      const client=workerMethod(worker,'guarded',replay,[0,100,-20,50]);
      await client.ready;
      client.close();
      assert.deepEqual(packet,{type:'init',side:'guarded',vehicles:3,rightMethod,snapshots:100,
        sigmaR:.4,slamModel:driveSlamRevision,slamVariant,wallSide});
    }
    assert.throws(()=>simulatorPageSettings({...base,rightMethod,apMode:'single'}),/APs require/);
    assert.throws(()=>simulatorPageSettings({...base,rightMethod:'spline-slam-range',slamVariant}),/Unknown SLAM variant/);
  }
});

test('a shared sensor recording gives the optional start survey to its own lane only',()=>{
  const input=simulatorPageSettings({...base,leftMethod:'drive-slam-survey',vehicles:2});
  const p=[[0,0],[3,4]],cov=[0,0,0];
  const wire=[1,2].map(t=>({t,configs:[{i:1,j:2,pHat_i:p[0],pHat_j:p[1],Sigma_i:cov,Sigma_j:cov,paths:[]}]}));
  const augmented=withSlamMeasurements({input,wire,truth:[{p},{p:[[1,0],[4,4]]}]},method,input);
  const lane=slot=>{
    const {input:cfg}=comparisonLane(input,slot);
    return augmented.wire.map(frame=>receiverWire(frame,cfg.rightMethod,cfg));
  };
  const survey=lane('echoSpline'),drive=lane('guarded');
  assert.equal(survey[0].slamDriveStarts.length,2);
  assert(!('slamDriveStarts' in drive[0]) && !('slamDrive' in drive[0]));
  assert.deepEqual(survey[1],drive[1]);
  assert.deepEqual(Object.keys(drive[1]).sort(),['configs','slamDirectRanges','slamDrive','t']);
  assert.deepEqual(drive[1].configs,[{i:1,j:2,paths:[]}]);
  for(const [k,frame] of augmented.wire.entries())assert.deepEqual(validateMeasuredSnapshot(frame),wire[k]);
});
