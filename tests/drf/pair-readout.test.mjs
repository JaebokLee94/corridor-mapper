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
  test(method+' uses the December 8 fit for both single and separated echoes',async()=>{
    const input=simulatorSettings({scene:'layered',wallSide:'upper',route:'random',vehicles:3,snapshots:14,
      sigmaP:0,sigmaD:.4,roughness:0,lambda0:0,specular:true,computeDevice:'cpu',rightMethod:method,pairMapStride:3,pairWarmupFrames:0});
    const domain=[0,30,-6,20],packets=Array.from({length:14},(_,i)=>wireAt(i+1));
    const active=new EchoComparison(input,domain,'guarded'),legacy={...input,upperMapRevision:undefined};
    const reduced=new EchoComparison(legacy,domain,'guarded');
    try{
      await Promise.all([active.loadModel(),reduced.loadModel()]);
      configureUpperPair(reduced,upperPairRecipe(input,method));
      let last;
      for(const wire of packets){
        const [actual,expected]=await Promise.all([active,reduced].map(e=>e.stepSide('guarded',wire)));
        assert.deepEqual(actual.curves,expected.curves,'frame '+wire.t);
        last=expected;
      }
      const final=await estimateFinalMaps(input,domain,packets);
      assert.deepEqual(final.guarded.curves,last.curves);
    }finally{active.close();reduced.close();}
  });
