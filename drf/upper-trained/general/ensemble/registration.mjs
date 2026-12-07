/** Fuse two independent causal positions and register each part of the primary map
 * with the local change in fleet centre. Each track is [V,2] in world metres. */
export function createBlender(){
 const centres=[];
 return (primary,joint)=>{
  const n=primary.estimatedPoses.length;
  if(!n||joint.estimatedPoses.length!==n)throw Error('Incomplete fleet estimate');
  const offsets=primary.estimatedPoses.map((p,i)=>p.map((v,k)=>.2*(joint.estimatedPoses[i][k]-v)));
  const positions=primary.estimatedPoses.map((p,i)=>p.map((v,k)=>v+offsets[i][k]));
  const centre=primary.estimatedPoses.reduce((s,p)=>s+p[0]/n,0);
  if(centres.length&&centre<=centres.at(-1)[0])throw Error('Expected advancing primary fleet');
  centres.push([centre,...[0,1].map(k=>offsets.reduce((s,p)=>s+p[k]/n,0))]);
  function register(point){
   const x=point[0];
   let h=centres.length-1,l=0;
   while(l<h){const m=(l+h)>>1;if(centres[m][0]<x)l=m+1;else h=m;}
   const a=centres[Math.max(0,l-1)],b=centres[l];
   const u=a[0]===b[0]?0:Math.max(0,Math.min(1,(x-a[0])/(b[0]-a[0])));
   return point.map((q,k)=>q+a[k+1]+u*(b[k+1]-a[k+1]));
  }
  return {estimatedPoses:positions,curves:primary.curves.map(line=>line.map(register))};
 };
}
