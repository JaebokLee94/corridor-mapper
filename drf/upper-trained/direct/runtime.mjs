const clean=new Map();
function bind(raw){
  if(clean.has(raw))return clean.get(raw);
  const vals={};for(const [k,v] of Object.entries(raw.params)){
    const bytes=Uint8Array.from(atob(v),c=>c.charCodeAt(0));vals[k]=new Float32Array(bytes.buffer);
  }
  const fitted={...raw,params:vals};clean.set(raw,fitted);return fitted;
}
function affine(v,w,b,tanh=false){
  const z=new Float64Array(b.length);for(let i=0;i<z.length;i++){
    let s=b[i];const k=i*v.length;for(let j=0;j<v.length;j++)s+=w[k+j]*v[j];z[i]=tanh?Math.tanh(s):s;
  }return z;
}
export class Motion{
  constructor(raw,n){this.model=bind(raw);this.n=n;this.t=0;this.vel=[0,0];this.buffers=raw.dilations.map(()=>[]);}
  step(x,anchor){
    const {params:p,width:H,dilations}=this.model,n=this.n,t=this.t++;
    if(x[0].length!==this.model.features) x=x.map(row=>row.slice(0,this.model.features));
    let side=1,prior;
    if(this.model.route || this.model.forwardCubic){
      if(this.model.route){
        side=x[0][4]<this.model.mid?1:-1;
        x=x.map(row=>{const a=row.slice();a[2]*=side;a[7]*=side;a[4]=(a[4]-this.model.mid)*side;return a;});
      }
      if(!t){const hx=x[0][2],hy=x[0][3],ax=x[0][4],ay=x[0][5],span=x.reduce((a,v)=>a+v[16],0)/n;
        this.basis=[1,hx,hy,ax,ay,hx*hx,hy*hy,ax*ax,ay*ay,hx*hy,hx*ax,hx*ay,hy*ax,hy*ay,ax*ay,span,x[0][1]];
      }
      prior=[0,0];
      if(this.model.forwardCubic){
        const time=t/99,basis=[time,time*time,time*time*time];
        this.basis.forEach((v,j)=>this.model.forwardCubic[j].forEach((c,k)=>{
          prior[0]+=v*basis[k]*c[0];prior[1]+=v*basis[k]*c[1];
        }));
      }else this.basis.forEach((v,j)=>{prior[0]+=v*this.model.route[j][t][0];prior[1]+=v*this.model.route[j][t][1];});
    }
    const layer=(k,v,act=false)=>affine(v,p[k+'.weight'],p[k+'.bias'],act);
    const loc=x.map(row=>layer('local',row.map((v,j)=>Math.max(-8,Math.min(8,(v-p.mu[j])/p.sd[j]))),true));
    const mean=new Float64Array(H);
    for(const z of loc)for(let i=0;i<H;i++)mean[i]+=z[i]/n;
    let z=loc.map(v=>layer('mix',[...v,...mean,...loc[0]],true));const zero=new Float64Array(H);
    for(let l=0;l<dilations.length;l++){
      const bank=this.buffers[l],past=bank.length===dilations[l]?bank.shift():null;bank.push(z);
      z=z.map((u,i)=>{const d=layer('layers.'+l,[...u,...(past?.[i]??zero)],true);return u.map((v,j)=>v+.5*d[j]);});
    }
    const ori=layer('world',z[0]),tau=x[0][6],base=prior??[tau*2.5*x[0][2],tau*2.5*x[0][3]];
    if(prior&&t){const v=layer('velocity',z[0],true);for(let j=0;j<2;j++)this.vel[j]+=.045*v[j];}
    const dx=base[0]+this.vel[0]+Math.min(1,tau*5)*ori[0],dy=base[1]+this.vel[1]+Math.min(1,tau*5)*ori[1];
    const R=layer('rot',z[0]),u=z.map(v=>layer('shape',v));
    return x.map((row,i)=>[anchor[0]+20*side*(dx+row[12]*R[0]+row[13]*R[2]+u[i][0]-u[0][0]),anchor[1]+20*(dy+row[12]*R[1]+row[13]*R[3]+u[i][1]-u[0][1])]);
  }
}
