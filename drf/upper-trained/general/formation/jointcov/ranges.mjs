import {frame,heights} from '../profile.mjs';

// Prefix rows contain N XY poses and E shortest reflected paths in metres.
// At T >= 5, form J'WJ and J'We for 51 heights and 5 knots per rigid motion.
const W=51,G=201,zeros=k=>new Float64Array(k),sq=x=>x*x;
export function rangeSystem(rows,lines){
  const T=rows.length,N=rows[0].poses.length,K=5,M=W+3*K;
  const h=heights(lines),H=zeros(M*M),b=zeros(M);
  const range=Array.from({length:N},()=>zeros(G));
  const index=new Int32Array(8),J=zeros(8);
  const votes=Array.from({length:101},()=>zeros(13));
  // Fractional pair weights keep many ranges from the same snapshot
  // from dominating the fit. Bounded influence for an ambiguous contact.
  const base=2/(N*(N-1)*.16);
  for(let t=0;t<T;t++){
    const {poses:p,edges}=rows[t],[cx,cy,radius]=frame(p);
    for(let i=0;i<N;i++)for(let k=0;k<G;k++)
      range[i][k]=Math.sqrt(sq(p[i][0]-k*.5)+sq(p[i][1]-h[k]));
    for(const [i,j,d,count=1] of edges){
      const a=range[i],c=range[j];
      let k=-1,best=Infinity,l=a[0]+c[0],mid=a[1]+c[1];
      for(let g=1;g<G-1;g++){
        const right=a[g+1]+c[g+1];
        if(mid<=l&&mid<=right&&mid<best){best=mid;k=g;}
        l=mid;mid=right;
      }
      if(k<0||Math.min(a[k],c[k])<1e-6)continue;
      // Project the common gradient onto the smooth wall normal at the
      // interior contact. A straight wall has exactly zero tangential score.
      const u=(p[i][0]-.5*k)/a[k],v=(p[i][1]-h[k])/a[k];
      const U=(p[j][0]-.5*k)/c[k],V=(p[j][1]-h[k])/c[k];
      const slope=h[k+1]-h[k-1],gy=(v+V-slope*(u+U))/(1+slope*slope),gx=-slope*gy;
      const ga=((p[i][0]-cx)*v-(p[i][1]-cy)*u+(p[j][0]-cx)*V-(p[j][1]-cy)*U)/radius;
      const e=d-best,w=base/(1+sq(e/.8));
      const uTime=K*t/(T-1);
      const h0=Math.floor(k/4),q=k/4-h0,t0=Math.floor(uTime),f=uTime-t0;
      let n=0;
      index[n]=h0;J[n++]=-gy*(1-q);
      if(q){index[n]=h0+1;J[n++]=-gy*q;}
      for(let j=0;j<3;j++){
        const g=j===0?ga:j===1?gx:gy;
        const k=W+j*K+t0;
        if(t0){index[n]=k-1;J[n++]=g*(1-f);}
        if(f){index[n]=k;J[n++]=g*f;}
      }
      for(let j=0;j<n;j++){
        const ix=index[j],a=w*J[j];
        b[ix]+=a*e;
        for(let l=0;l<n;l++)H[ix*M+index[l]]+=a*J[l];
      }
      {
        const x=Math.round(k/2),s=votes[x];
        s[0]+=w;s[1]+=w*e;s[2]+=w*Math.abs(e);s[3]+=w*gx;s[4]+=w*gy;
        s[5]+=w*gx*e;s[6]+=w*gy*e;s[7]+=w*gx*gx;s[8]+=w*ga*ga;
        s[9]+=w*t/100;s[10]+=w*t*t/10000;s[11]+=w*count;s[12]+=base;
      }
    }
  }
  return {T,N,K,M,h,H,b,votes};
}
