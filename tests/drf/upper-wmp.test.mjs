import test from 'node:test';
import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import { EchoComparison } from '../../drf/echo-comparison.mjs';
import { simulatorSettings } from '../../drf/experiment-settings.mjs';
import { UpperWMP } from '../../drf/upper-wmp.mjs';

const fixture=JSON.parse(readFileSync(new URL('./pspt-reference.json',import.meta.url)));

test('WM-P recovers each tracker’s whole measured prefix when distinct echoes appear and disappear',()=>{
  const opts=simulatorSettings({scene:'layered',wallSide:'upper',route:'random',vehicles:3,snapshots:20,
    sigmaP:0,sigmaD:.4,specular:true,roughness:0,lambda0:0,rightMethod:'wmp'});
  const domain=[0,100,-20,50],archive={...opts,upperMapRevision:undefined};
  const active=new EchoComparison(opts,domain,'guarded');
  const prior=new EchoComparison(archive,domain,'guarded'),compact=new EchoComparison(opts,domain,'guarded');
  // The compact and archive controls keep receiving all observations independently.
  compact.wmp=new UpperWMP({...active.wmp.options,nx:100,ny:100},2);
  let switches=0,observedRows=0,last=false;
  for(const packet of fixture.cases[0].wire.slice(0,20)){
    const dual=packet.t>3 && packet.t<=10;
    const wire={t:packet.t,configs:packet.configs.map(c=>{
      const focal=Math.hypot(c.pHat_i[0]-c.pHat_j[0],c.pHat_i[1]-c.pHat_j[1]);
      const d=c.paths.find(p=>p.dHat>focal)?.dHat??(focal+15);
      const a={dHat:d,sigmaD:.4};
      return {...c,paths:dual?[a,{dHat:d+4,sigmaD:.4}]:[a]};
    })};
    const expectedOld=prior.stepSide('guarded',wire),expectedCompact=compact.stepSide('guarded',wire);
    const current=active.stepSide('guarded',wire),selectOld=packet.t>=7 && packet.t<=13;
    const expected=selectOld?expectedOld:expectedCompact;
    assert.equal(active.wmp.original,selectOld);
    assert.deepEqual(current.candidates,expected.candidates);
    assert.deepEqual(current.bridges,expected.bridges);
    if(selectOld!==last)switches++;
    last=selectOld; observedRows+=current.candidates.length;
  }
  assert.equal(switches,2);
  assert.ok(observedRows>0);
});
