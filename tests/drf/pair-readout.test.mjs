import test from 'node:test';
import assert from 'node:assert/strict';
import {EchoComparison,estimateFinalMaps} from '../../drf/echo-comparison.mjs';
import {simulatorSettings} from '../../drf/experiment-settings.mjs';
import {upperPairRecipe} from '../../drf/echo-pair-selection/upper-pair-info.mjs';
import {configureUpperPair} from '../../drf/echo-pair-selection/upper-map-policy.mjs';

// The first and last part contain one horizontal reflector. The middle part
// adds a second reflector with independent, exact image-method ranges.
function wireAt(t){
  const poses=[[t,1],[t+2,-1],[t+5,2]],configs=[];
  for(let i=0;i<3;i++)for(let j=i+1;j<3;j++){
    const a=poses[i],b=poses[j],walls=t>=4 && t<=8?[8,12]:[8];
    configs.push({i:i+1,j:j+1,pHat_i:a,pHat_j:b,Sigma_i:[0,0,0],Sigma_j:[0,0,0],
      paths:walls.map(y=>({dHat:Math.hypot(a[0]-b[0],2*y-a[1]-b[1]),sigmaD:.4}))});
  }
  return {t,configs};
}

for(const method of ['pair-ridge','pair-gbdt','pair-extra-trees'])
  test(method+' retains both measured histories when the active readout changes',async()=>{
    const input=simulatorSettings({scene:'layered',wallSide:'upper',route:'random',vehicles:3,snapshots:14,
      sigmaP:0,sigmaD:.4,roughness:0,lambda0:0,specular:true,computeDevice:'cpu',rightMethod:method,pairMapStride:3,pairWarmupFrames:0});
    const domain=[0,30,-6,20],packets=Array.from({length:14},(_,i)=>wireAt(i+1));
    const active=new EchoComparison(input,domain,'guarded'),legacy={...input,upperMapRevision:undefined};
    const historical=new EchoComparison(legacy,domain,'guarded'),reduced=new EchoComparison(legacy,domain,'guarded');
    try{
      await Promise.all([active,historical,reduced].map(e=>e.loadModel()));
      configureUpperPair(reduced,upperPairRecipe(input,method));
      let last,branch;
      for(const wire of packets){
        const [actual,old,fast]=await Promise.all([active,historical,reduced].map(e=>e.stepSide('guarded',wire)));
        // At t=6 and t=10 exactly half the history has two resolved ranges.
        // A held map stays with the model that produced the last fit.
        if(active.mapDue(wire.t))branch=wire.t>=7 && wire.t<=9?'historical':'reduced';
        assert.equal(actual.pairReadout,branch);
        assert.deepEqual(actual.curves,(branch==='historical'?old:fast).curves,'frame '+wire.t);
        last=actual;
      }
      const final=await estimateFinalMaps(input,domain,packets);
      assert.equal(final.guarded.pairReadout,last.pairReadout);
      assert.deepEqual(final.guarded.curves,last.curves);
      const short=await estimateFinalMaps(input,domain,packets.slice(0,8));
      assert.equal(short.guarded.pairReadout,'historical');
      const shortReference=await estimateFinalMaps(legacy,domain,packets.slice(0,8));
      assert.deepEqual(short.guarded.curves,shortReference.guarded.curves);
    }finally{active.close();historical.close();reduced.close();}
  });
