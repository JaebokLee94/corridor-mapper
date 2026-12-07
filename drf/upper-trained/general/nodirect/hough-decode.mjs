export const NX=101,NY=111,Y0=-13,DY=.55;
export function decode(logits,smooth=1,cut=.1){
 const n=NX,m=NY,backs=new Int16Array(n*m);let prev=Float64Array.from(logits.slice(0,m));
 for(let x=1;x<n;x++){
  const next=new Float64Array(m);
  for(let j=0;j<m;j++){let v=-Infinity,idx=j;
   for(let k=Math.max(0,j-4);k<=Math.min(m-1,j+4);k++){const q=prev[k]-smooth*(k-j)**2;if(q>v){idx=k;v=q;}}
   next[j]=v+logits[x*m+j];backs[x*m+j]=idx;
  }prev=next;
 }
 let j=0;for(let k=1;k<m;k++)if(prev[k]>prev[j])j=k;
 const best=[];for(let x=n-1;x>=0;x--){best[x]=j;j=backs[x*m+j];}
 const profile=best.map((v,x)=>{
  const row=logits.slice(x*m,(x+1)*m);let maxi=-Infinity;for(const l of row)maxi=Math.max(maxi,l);
  let sum=0,hit=0,loc=0;for(let k=0;k<m;k++){const p=Math.exp(row[k]-maxi);sum+=p;if(Math.abs(k-v)<=1){hit+=p;loc+=k*p;}}
  return [x,Y0+DY*(hit?loc/hit:v),hit/sum];
 });
 const threshold=cut<0?profile.map(p=>p[2]).sort((a,b)=>a-b)[Math.floor(-cut*100)]:cut;
 const curves=[];let segment=[];for(const [x,y,c] of profile){if(c>=threshold)segment.push([x,y]);else{if(segment.length>=2)curves.push(segment);segment=[];}}
 if(segment.length>=2)curves.push(segment);
 return {curves,profile};
}
