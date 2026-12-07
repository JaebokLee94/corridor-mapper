import test from 'node:test';
import assert from 'node:assert/strict';
import {connectShortWallGaps, slamWallReadout} from '../../drf/slam-wall-continuity.mjs';

const run = (x, end, y=0, slope=0) => Array.from({length:end-x+1}, (_, i) => [x+i,y+slope*i]);

test('linear SLAM gaps preserve supported and held coordinates and never alter poses', () => {
  const slopes = .2, segments = [[0,6],[10,17],[20,24]].map(([a,b]) => run(a,b,a*slopes,slopes));
  segments.forEach(Object.freeze);
  const pose = [[16,8]], read = slamWallReadout('upper');
  const result = read({curves:segments, estimatedPoses:pose});
  assert.deepEqual(result.curves,[segments.flat()]);
  assert.equal(result.supportedCurves,segments);
  assert.equal(result.estimatedPoses,pose);
  assert.deepEqual(result.interpolatedCurves,[[segments[0].at(-1),segments[1][0]],[segments[1].at(-1),segments[2][0]]]);
  assert.equal(read({curves:segments}).curves,result.curves);
});

test('open long gaps, isolated tips, laterally shifted parallel walls and conflicting tangents', () => {
  for (const segments of [
    [run(0,8),run(14,30)], [run(0,2),run(6,15)],
    [run(0,7),run(11,18,1.1)], [run(0,7,0,1),run(11,18,7,-1)],
    [run(0,8),run(4,16)]
  ]) {
    assert.equal(connectShortWallGaps(segments).curves,segments);
  }
});

test('retain both wall identities, including ambiguous side splits', () => {
  const a=run(0,8), b=run(11,20), c=run(0,8,5), d=run(11,20,5);
  const both=connectShortWallGaps([a,b,c,d],'both');
  assert.deepEqual(both.curves,[[...a,...b],[...c,...d]]);
  const uncertain=[a,b];
  assert.equal(connectShortWallGaps(uncertain,'both').curves,uncertain);
  assert.deepEqual(connectShortWallGaps([a,b,run(0,3),run(1,4)],'both').interpolatedCurves,[]);
});
