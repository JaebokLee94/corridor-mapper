// Exchange i and j and the entire feature vector changes sign. On a flat
// reflector q_ik² = r_ik² - d_ik² = 4 h_i h_k. With common receiver k,
// r_jk - r_ik approximates y_i - y_j; learn corrections for nonzero baselines.
// Inputs: measured (echo, direct) lengths to k, direct i-j distance, all in m.
export function heightFeatures(r,d,s,e,b){
  const q=(x,y)=>Math.sqrt(Math.max(0,x*x-y*y));
  const u=q(r,d),v=q(s,e),l=Math.max(2,r+s),a=s-r,c=(d*d-e*e)/l;
  return [a,c,v-u,a*b/l,c*b/l,a*Math.abs(a)/l,(v-u)*b/l,a*(d+e)/l];
}

// Ridge fit from tools/learned/drive-height.mjs on 32,762 static triples.
const beta=[1.5202683743988643,0.9400596072888395,-0.6181673825195569,1.7096564168717583,-0.9321095203583684,-2.4629206697070036,0.7675376066833067,0.32546357162720246];

// Aggregate shared-receiver votes for the signed *initial* y separation.
// Correlated votes are averaged within a pair, not counted as independent
// measurements. A single wall side is needed for the sign. O(V³) time.
export function heightVotes(links,ranges,moves,side){
  if(side==='both')return [];
  const n=moves.length,echo=Array.from({length:n},()=>[]),d=Array.from({length:n},()=>[]);
  for(const {i,j,dHat} of ranges)d[i][j]=d[j][i]=Math.max(.01,dHat);
  for(const {i,j,paths} of links)echo[i][j]=echo[j][i]=paths.find(p=>p.dHat>0)?.dHat;
  const votes=[];
  for(const {i,j} of ranges){
    let sum=0,count=0;
    for(let k=0;k<n;k++){
      if(!echo[i][k]||!echo[j][k]||!d[i][k]||!d[j][k])continue;
      const x=heightFeatures(echo[i][k],d[i][k],echo[j][k],d[j][k],d[i][j]);
      sum+=x.reduce((z,v,l)=>z+v*beta[l],0);
      count++;
    }
    if(count)votes.push({i,j,y:(side==='lower'?-1:1)*sum/count-moves[i][1]+moves[j][1]});
  }
  return votes;
}
