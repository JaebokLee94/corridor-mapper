import {InitialSurveyStudent} from './survey-student.mjs';
import motionWeights from './survey-motion-weights.mjs';
import {measuredShape} from './gauge-head.mjs';
import {MetricSurvey} from './metric-survey.mjs';
import surveyWeights from './survey-weights.mjs';
import {createSurveyTeacher} from './survey-teacher.mjs';
import {recoverRangeShape} from './survey-shape.mjs';

const copyPoints = points => points.map(([x,y]) => [x,y]);
const blend = (general,nominal,weight) =>
  general.map((p,i) => p.map((v,k) => v+weight*(nominal[i][k]-v)));

// Pair packets contain only anonymous reflector lengths and measured Direct ranges.
// Preserve the receiver's one-based identifiers. A nonpositive range has no weight.
function rangesFor(wire,n) {
  const valid=new Map();
  for(const {i,j,dHat} of wire.slamDirectRanges??[]) {
    if(!Number.isInteger(i)||!Number.isInteger(j)||i<1||j>n||j<=i||!Number.isFinite(dHat)||dHat<=0)continue;
    valid.set(i*n+j,{i,j,dHat});
  }
  return Array.from(valid.values());
}

function replay(starts,packets) {
  const teacher=createSurveyTeacher(starts);
  return {teacher,history:packets.map(packet=>teacher.step(packet))};
}

/** A Direct receiver's already observed packets and specialist state update the
 * survey posterior. step returns a live fleet [N][2]. mapPositions() returns
 * [observed T][N][2] registered for that current map. It never modifies the
 * prior live positions. Teacher refreshes use only the stored prefix.
 * Initialization (single V1, connected positive Direct-range graph) is managed
 * by the containing receiver. Shared weights support N=2..20.
 */
export function createDirectSurvey() {
  const survey=new MetricSurvey(surveyWeights()),motion=new InitialSurveyStudent(motionWeights()),packets=[],measurements=[],broadHistory=[];
  let latestSurvey,liveTeacher,cache,activeReplay,currentWeight;
  return {
    observe(wire,{specialist,hidden,broad,weight}) {
      if(wire.t!==packets.length+1)throw new RangeError('Expected the next Direct receiver packet');
      const ranges=rangesFor(wire,specialist.length);
      const packet={t:wire.t,configs:(wire.configs??[]).map(({i,j,paths})=>({
        i,j,paths:(paths??[]).filter(p=>p.dHat>0&&Number.isFinite(p.dHat)).map(({dHat})=>({dHat}))
      }))};
      const initial=wire.t===1?measuredShape(specialist,ranges):undefined;
      const current=motion.step(hidden,specialist,initial).poses;
      latestSurvey=survey.step({...packet,slamDirectRanges:ranges},hidden,specialist);
      packets.push(packet);measurements.push(ranges);broadHistory.push(copyPoints(broad));
      currentWeight=weight;cache=null;activeReplay=null;
      const refresh=wire.t===1||wire.t===5||wire.t>=13&&(wire.t-13)%8===0;
      let endpoint;
      if(refresh) {
        activeReplay=replay(latestSurvey,packets);
        liveTeacher=activeReplay.teacher;
        endpoint=activeReplay.history.at(-1);
      }else endpoint=liveTeacher.step(packet);
      return blend(broad,blend(current,endpoint,.5),weight);
    },
    mapPositions(through=packets.length) {
      if(!Number.isInteger(through)||through<0||through>packets.length)throw new RangeError('Only received packets can be replayed');
      if(!through)return [];
      if(cache&&cache.through===through)return cache.history;
      const teacherHistory=activeReplay?.history??replay(latestSurvey,packets.slice(0,through)).history;
      const history=teacherHistory.slice(0,through).map((q,t)=>{
        const world=blend(broadHistory[t],q,currentWeight);
        return recoverRangeShape(world,measurements[t],{first:t===0});
      });
      cache={through,history};return history;
    },
    // Timestamps used for parity and audit of the causal survey.
    get estimatedStarts(){return latestSurvey?copyPoints(latestSurvey):null;}
  };
}
