import test from 'node:test';
import assert from 'node:assert/strict';
import {EchoSpline} from '../../drf/echospline.mjs';
import {experimentSettings} from '../../drf/experiment-settings.mjs';
import {createPSPTEvaluator} from '../../drf/pspt-evaluate.mjs';
function flat(t,level,spread=true){
  const positions=[[t-1,1],[t+1,spread?-1:1],[t+4,spread?2:1]],configs=[];
  for(let i=0;i<3;i++)for(let j=i+1;j<3;j++){
    const a=positions[i],b=positions[j];configs.push({i:i+1,j:j+1,pHat_i:a,pHat_j:b,paths:[{dHat:Math.hypot(a[0]-b[0],2*level-a[1]-b[1])}]});
  }return {t,configs};
}
test('multi-echo fit recovers a flat reflector from exact image-source distances; reflection ambiguity returns both mirror walls',()=>{
  for(const level of [8,-8]){
    const method=new EchoSpline();for(let t=1;t<=20;t++)method.observe(flat(t,level));
    const {curves,ambiguous}=method.estimate();assert.equal(ambiguous,false);assert.ok(curves.flat().length>90);
    for(const [,y] of curves.flat())assert.ok(Math.abs(y-level)<.005);
  }
  const blind=new EchoSpline();for(let t=1;t<=20;t++)blind.observe(flat(t,8,false));
  const both=blind.estimate();
  assert.equal(both.ambiguous,true);
  // All vehicles have y=1. The image of y=8 across their track is y=-6.
  assert.deepEqual(both.curves.map(c=>Math.round(c[0][1])).sort((a,b)=>a-b),[-6,8]);
  const legacy=new EchoSpline({initializer:'common-tangent'});
  for(let t=1;t<=20;t++)legacy.observe(flat(t,8,false));
  assert.deepEqual(legacy.estimate().curves,[]);
});
test('initial spline reproduces a constant height and declines an underdetermined fit',()=>{
  let initial;
  const method=new EchoSpline({upper:true,stationaryCandidates:()=>heights=>{
    initial??=heights;return null;
  }});
  for(let t=1;t<=12;t++)method.observe(flat(t,8));
  method.estimate();
  // B-splines reproduce constants, and a constant coefficient vector has zero second differences.
  assert.ok(initial.every(y=>Math.abs(y-8)<1e-11));

  // Repeating one basis row cannot constrain the slope in the penalty's affine null space.
  method.grid.B=method.grid.B.map(()=>method.grid.B[0]);
  const rejected=method.estimate(true);
  assert.deepEqual(rejected.curves,[]);
  assert.equal(rejected.matchedEchoes,0);
  assert.equal(rejected.fit,undefined);
});
test('support reach changes output extent; input and parameter validation preserve reproducibility',()=>{
  const lengths=[1,8].map(support=>{const method=new EchoSpline({upper:true,spacing:4,support});
    for(let t=1;t<=10;t++)method.observe(flat(t,8));return method.estimate().curves.flat().length;});
  assert.ok(lengths[1]>lengths[0]);assert.equal(experimentSettings({echoKnotM:'4',echoSupportM:5}).echoKnotM,4);assert.throws(()=>experimentSettings({echoKnotM:0}));
});
test('explicit stage device choices survive settings round trips',()=>{
  assert.equal(experimentSettings(experimentSettings({echoBackend:'cpu'})).echoBackend,'cpu');
  assert.equal(experimentSettings(experimentSettings({echoBackend:'gpu'})).echoBackend,'gpu');
  assert.throws(()=>experimentSettings({echoBackend:'other'}),/device/);
});
test('fitted curve uses whole-map geometry, without fabricated fragment decisions or bridges',()=>{
  const s={walls:[[[0,8],[10,8]]],input:{},truth:[{t:1,configs:[]}]};
  const e=createPSPTEvaluator(s,{}).step({t:1,candidates:[],curves:[[[0,8],[10,8]]]}, {diagnostics:{}});
  assert.equal(e.interpolation.rawMap.mapF1,1);assert.equal(e.precision,null);assert.equal(e.supportedCount,null);assert.equal(e.firstSupportCount,null);
});

test('reused inverse points survive a late turn, returned diagnostics edits and both mirror hypotheses',()=>{
  const online=new EchoSpline(),history=[];
  for(let t=1;t<=16;t++){
    const wire=flat(t,8);
    if(t>=13)for(const c of wire.configs){c.pHat_i[1]+=.1*(t-12);c.pHat_j[1]+=.1*(t-12);}
    history.push(wire);
    const cached=online.step(wire,true),fresh=new EchoSpline();
    for(const frame of history)fresh.observe(frame);
    assert.deepEqual(cached,fresh.estimate(true));
    if(cached.fit)cached.fit.points[0][1]+=100;
  }
});

test('a conservative stationarity mask keeps the full-grid fit, including lower-wall diagnostics',()=>{
  const cpu=new EchoSpline();const testedSigns=new Set();
  const masked=new EchoSpline({stationaryCandidates:(x,obs,sign)=>{
    testedSigns.add(sign);
    const words=new Uint32Array(obs.length*Math.ceil(x.length/32)).fill(0xffffffff);
    return ()=>words;
  }});
  for(let t=1;t<=12;t++){
    const wire=flat(t,-8);
    assert.deepEqual(masked.step(wire,true),cpu.step(wire,true));
  }
  assert.deepEqual([...testedSigns].sort(),[-1,1]);
});

test('closed short tracks retain their end velocities after missing echoes and a later turn',()=>{
  const cached=new EchoSpline(),history=[];
  for(let t=1;t<=22;t++){
    const wire=flat(t,8);
    for(const config of wire.configs){
      if(config.i===1&&config.j===2&&t>6&&t<=12)config.paths=[];
      if(t>10){
        config.pHat_i=[config.pHat_i[0],config.pHat_i[1]+.06*(t-10)];
        config.pHat_j=[config.pHat_j[0],config.pHat_j[1]+.06*(t-10)];
      }
    }
    history.push(wire);
    const actual=cached.step(wire,true),fresh=new EchoSpline();
    for(const frame of history)fresh.observe(frame);
    assert.deepEqual(actual,fresh.estimate(true));
  }
});

test('the spline uses measured poses at every prefix, including a leftward expansion without echoes',()=>{
  const method=new EchoSpline({upper:true});
  const history=[];
  for(let t=1;t<=13;t++){
    const wire=flat(t,8);
    for(const c of wire.configs){
      c.pHat_i=[c.pHat_i[0]+112.07,c.pHat_i[1]];
      c.pHat_j=[c.pHat_j[0]+112.07,c.pHat_j[1]];
    }
    if(t===13)wire.configs.push({i:4,j:5,pHat_i:[-3.14,1],pHat_j:[111,0],paths:[]});
    history.push(wire);
    const result=method.step(wire,true);
    const lo=t===13?-8.14:107.07,hi=t+4+112.07+5;
    assert.deepEqual(method.limits,[lo,hi]);
    if(t<5)continue;
    const fit=result.fit;
    assert.ok(fit && fit.x[0]===lo);
    assert.ok(fit.x.at(-1)<=hi && hi-fit.x.at(-1)<.2+1e-12);
    assert.ok(fit.points.every(p=>p[0]>=lo&&p[0]<=hi));
    const fresh=new EchoSpline({upper:true});
    history.forEach(w=>fresh.observe(w));
    assert.deepEqual(result,fresh.estimate(true));
  }
});

test('external tangent contacts recover both endpoints of a known tilted mirror and handle degeneracy',async()=>{
  const {commonTangents}=await import('../../drf/common-tangent.mjs');
  const slope=.35,bias=9,norm=Math.hypot(1,slope),n=[-slope/norm,1/norm];
  const signed=([x,y])=>(y-slope*x-bias)/norm;
  const exact=p=>{
    const reflected=p.b.map((v,k)=>v-2*signed(p.b)*n[k]);
    const fraction=-signed(p.a)/(signed(reflected)-signed(p.a));
    return {r:Math.hypot(p.a[0]-reflected[0],p.a[1]-reflected[1]),hit:p.a.map((v,k)=>v+fraction*(reflected[k]-v))};
  };
  const p={a:[-2,2],b:[2,.5]},q={a:[-.7,2.1],b:[3.1,.4]};
  const a=exact(p),b=exact(q),line=commonTangents(p,a.r,q,b.r).find(v=>v.normal[1]>0&&Math.abs(v.slope-slope)<1e-8);
  assert.ok(line);
  for(const [actual,expected] of [[line.previous,a.hit],[line.current,b.hit]])
    assert.ok(Math.hypot(actual[0]-expected[0],actual[1]-expected[1])<1e-8);
  assert.equal(commonTangents(p,a.r,p,a.r).status,'identical');
  assert.equal(commonTangents(p,1,q,b.r).status,'degenerate');
  const circle=x=>({a:[x,0],b:[x,0]});
  assert.equal(commonTangents(circle(0),2,circle(1),4).length,1);
  assert.equal(commonTangents(circle(0),2,circle(.5),4).length,0);
});

test('a missing pair packet splits tracks; short identifiable tracks still contribute',()=>{
  const m=new EchoSpline({upper:true});
  for(let t=1;t<=7;t++){
    const w=flat(t,8);w.configs=t===4?[]:[w.configs[0]];
    m.observe(w);
  }
  assert.deepEqual(m.tracks.map(track=>track.length),[3,3]);
  const {fit}=m.estimate(true);
  assert.ok(fit.points.length>=5);
  assert.ok(fit.points.every(([,y])=>Math.abs(y-8)<1e-9));
});

test('a received empty packet coasts once, and a nonempty unrelated measurement ends a track',()=>{
  const run=lengths=>{
    const method=new EchoSpline();
    lengths.forEach((ranges,i)=>{
      const frame=flat(i+1,8);frame.configs=frame.configs.slice(0,1);
      frame.configs[0].paths=ranges.map(dHat=>({dHat}));
      method.observe(frame);
    });
    return method.tracks.map(tr=>tr.map(row=>row.p.t));
  };
  assert.deepEqual(run([[20],[21],[],[23]]),[[1,2,4]]);
  assert.deepEqual(run([[20],[21],[],[],[24]]),[[1,2],[5]]);
  assert.deepEqual(run([[20],[21],[40],[23]]),[[1,2],[3],[4]]);
});
