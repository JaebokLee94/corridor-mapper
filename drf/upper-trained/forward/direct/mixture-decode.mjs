// Three learned conditional wall heights per x. Select a continuous mode by
// maximizing local density, with a first-difference penalty on the mode's
// offset from the predicted central branch. Complexity O(3² X).
const softplus=x=>Math.max(0,x)+Math.log1p(Math.exp(-Math.abs(x)));
export function decodeMixture(rows,base) {
  const states=rows.map((u,x)=>{
    const middle=base[x]+5*u[0],offset=[-4*softplus(u[1]),0,4*softplus(u[2])];
    const sd=u.slice(3,6).map(z=>.25+3*softplus(z)),logits=u.slice(6,9);
    const peak=Math.max(...logits),w=logits.map(z=>Math.exp(z-peak)),sum=w.reduce((a,b)=>a+b,0);
    const prob=offset.map(q=>offset.reduce((a,r,j)=>
      a+w[j]/sum*.4/Math.hypot(sd[j],.4)*Math.exp(-.5*((q-r)/Math.hypot(sd[j],.4))**2),0));
    return {middle,offset,prob};
  });
  const back=[],cost0=states[0].prob.map(v=>-Math.log(Math.max(1e-12,v)));
  let prev=cost0;
  for(let t=1;t<states.length;t++){
    const inds=[],next=states[t].prob.map((p,j)=>{
      const errors=prev.map((v,k)=>v+.12*Math.abs(states[t].offset[j]-states[t-1].offset[k]));
      const m=Math.min(...errors);inds.push(errors.indexOf(m));return m-Math.log(Math.max(1e-12,p));
    });back[t]=inds;prev=next;
  }
  let k=prev.indexOf(Math.min(...prev));const result=Array(states.length);
  for(let t=states.length-1;t>=0;t--){
    const s=states[t];result[t]=[s.middle+s.offset[k],s.prob[k]];
    if(t)k=back[t][k];
  }
  return result;
}
