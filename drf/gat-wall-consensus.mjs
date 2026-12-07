import {GatGpr,refineGatContacts} from './gat-gpr.mjs';

// The ellipse support in direction n is m ± Qn/sqrt(nᵀQn). A learned conditional
// contact distribution uses the GAT point, branch odds and the previous three
// measured ranges reflected across this hypothesized tangent. The fixed 100 m
// world x grid belongs to this opt-in simulator mode. Each fit has its own y origin.
// Finite 100 m map: x step 1 m, y step .25 m; gradients follow 25 tangent
// directions. One observation costs O(25 * reach) and holds 2 additive grids
// per side. The MAP readout costs O(xBins * yBins * transitionWidth) plus the
// original Gaussian process on at most 101 retained consensus anchors.
const angles=Array.from({length:25},(_,i)=>(-75+6.25*i)*Math.PI/180);
const normalsAndSlopes=angles.map(a=>[-Math.sin(a),Math.cos(a),Math.tan(a)]);
const xBins=101,yBins=801,verticalStep=.25;
const clamp=(v,a,b)=>Math.max(a,Math.min(b,v));
export class ConsensusContacts {
 constructor(normalization,coefficients,reach=1.4,temperature=1){
  this.norm=normalization;this.w=coefficients;this.reach=reach;this.temperature=temperature;
  this.mass=new Float64Array(2*xBins*yBins);this.slope=new Float64Array(this.mass.length);
 }
 observe(rows,pred){
  const {mu,sd}=this.norm;
  const frame=rows.map(v=>[v[0]*sd[0]+mu[0],v[1]*sd[1]+mu[1],v[2]*sd[0]+mu[0],v[3]*sd[1]+mu[1],v[4]*sd[2]+mu[2]]);
  const [ax,ay,bx,by,d]=frame[0],vx=bx-ax,vy=by-ay,mx=(ax+bx)/2,my=(ay+by)/2,e=d*d-vx*vx-vy*vy;
  if(!(e>0))return;
  this.origin??=Math.floor(my)-100;
  const q=1/(1+Math.exp(-clamp(pred[16],-30,30))),values=[],w=this.w;let peak=-Infinity;
  for(let s=0;s<2;s++){
   const sign=2*s-1,px=pred[s*8],py=pred[s*8+1],da=Math.max(1e-6,Math.hypot(px-ax,py-ay)),db=Math.max(1e-6,Math.hypot(px-bx,py-by));
   const gx=(px-ax)/da+(px-bx)/db,gy=(py-ay)/da+(py-by)/db,gn=Math.max(1e-6,Math.hypot(gx,gy)),logOdds=Math.log(Math.max(.02,s?q:1-q));
   for(const [ux,uy,slope] of normalsAndSlopes){
    const dot=vx*ux+vy*uy,den=2*Math.sqrt(e+dot*dot),x=mx+sign*(e*ux+vx*dot)/den,y=my+sign*(e*uy+vy*dot)/den;
    const dist=Math.hypot(x-px,y-py),alignment=1-clamp(Math.abs(gx*ux+gy*uy)/gn,0,1);
    const errs=[];
    for(let k=1;k<4;k++){
     const [a,b,c,f,r]=frame[k],h=2*((x-a)*ux+(y-b)*uy);
     errs.push(Math.abs(Math.hypot(a+h*ux-c,b+h*uy-f)-r));
    }
    const median=errs[0]+errs[1]+errs[2]-Math.min(...errs)-Math.max(...errs);
    const score=(w[0]*Math.log1p(dist)+w[1]*Math.min(3,dist/5)+w[2]*logOdds+w[3]*alignment+w[4]*Math.min(12,Math.abs(x-px))/5+w[5]*Math.min(4,median)+w[6]*Math.min(4,errs[2])+w[7]*Math.abs(ux)+w[8]*uy+w[9]*sign)/this.temperature;
    values.push({s,x,y,slope,score});peak=Math.max(score,peak);
   }
  }
  // Normalize jointly over tangent directions and branch signs.
  let total=0;for(const v of values)total+=(v.p=Math.exp(v.score-peak));
  const reach=this.reach;
  for(const {s,x,y,slope,p} of values){
   const prob=p/total;if(prob<.00005)continue;
   const lo=Math.max(0,Math.ceil(x-2*reach)),hi=Math.min(xBins-1,Math.floor(x+2*reach));
   for(let cx=lo;cx<=hi;cx++){
    const dx=cx-x,z=(y+dx*slope-this.origin)/verticalStep,iy=Math.floor(z);if(iy<0||iy>=yBins-1)continue;
    const mass=prob*Math.exp(-.5*(dx/reach)**2),weightHi=mass*(z-iy),weightLo=mass-weightHi,idx=(s*xBins+cx)*yBins+iy;
    this.mass[idx]+=weightLo;this.mass[idx+1]+=weightHi;this.slope[idx]+=weightLo*slope;this.slope[idx+1]+=weightHi*slope;
   }
  }
 }
 curves(rt,{smooth=.4,continuity=.45,minimum=.15,slopePenalty=1}={}){
  if(this.origin===undefined)return [];
  const lines=[];
  for(let side=0;side<2;side++){
   // Smooth the measured contact votes vertically and retain their local slope.
   const masses=new Float64Array(xBins*yBins),slopes=new Float64Array(xBins*yBins),peaks=new Float64Array(xBins),reach=Math.ceil(3*smooth/verticalStep);
   const weights=Array.from({length:2*reach+1},(_,k)=>Math.exp(-.5*((k-reach)*verticalStep/smooth)**2));const off=side*xBins*yBins;
   let bottom=yBins,top=0;
   for(let x=0;x<xBins;x++)for(let j=0;j<yBins;j++){
    const k=x*yBins+j,q=this.mass[off+k];if(!q)continue;
    bottom=Math.min(bottom,j);top=Math.max(top,j);
    for(let d=Math.max(-j,-reach);d<=Math.min(yBins-1-j,reach);d++){
     const v=weights[d+reach];masses[k+d]+=q*v;slopes[k+d]+=this.slope[off+k]*v;
    }
   }
   bottom=Math.max(0,bottom-reach);top=Math.min(yBins-1,top+reach);
   for(let x=0;x<xBins;x++)for(let j=bottom;j<=top;j++)peaks[x]=Math.max(peaks[x],masses[x*yBins+j]);
   const lo=peaks.findIndex(v=>v>=minimum),hi=peaks.findLastIndex(v=>v>=minimum);if(lo<0||hi-lo<3)continue;
   let previous=new Float64Array(yBins).fill(-1e9),next=new Float64Array(yBins).fill(-1e9);
   // The path penalizes a step incompatible with the tangent in adjacent bins.
   const back=new Int16Array(xBins*yBins),span=22;
   for(let x=lo;x<=hi;x++){
    const base=x*yBins,qmax=peaks[x],confidence=Math.min(1,qmax/.5);
    for(let y=bottom;y<=top;y++){
     const k=base+y,m=masses[k],value=confidence*Math.log((m/(qmax+1e-9))+.04);
     if(x===lo){next[y]=value;continue;}
     let best=-1e15,bestJ=y;
     const localSlope=m>1e-9?slopes[k]/m:0;
     for(let j=Math.max(bottom,y-span);j<=Math.min(top,y+span);j++){
      const delta=(y-j)*verticalStep,prevIndex=base-yBins+j,p0=masses[prevIndex],oldSlope=p0>1e-9?slopes[prevIndex]/p0:0;
      const err=Math.abs(delta-slopePenalty*(oldSlope+localSlope)/2);
      const v=previous[j]-continuity*(err+.15*Math.abs(delta));
      if(v>best){best=v;bestJ=j;}
     }
     next[y]=best+value;back[k]=bestJ;
    }
    [next,previous]=[previous,next];
   }
   let y=bottom;for(let j=bottom+1;j<=top;j++)if(previous[j]>previous[y])y=j;
   const pts=[];
   for(let x=hi;x>=lo;x--){
    const base=x*yBins,k=base+y;let total=0,sum=0;
    for(let j=Math.max(0,y-2);j<=Math.min(yBins-1,y+2);j++){const v=masses[base+j];sum+=j*v;total+=v;}
    if(masses[k]>=Math.max(.03,.07*peaks[x]))pts.push([x,this.origin+verticalStep*(total?sum/total:y)]);
    y=back[k];
   }
   // The public RBF GP interpolates positions supported by the selected path.
   pts.reverse();if(pts.length<4)continue;
   const start=pts[0][0],end=pts.at(-1)[0],query=Float64Array.from({length:Math.max(5,Math.round((end-start)*4)+1)},(_,i)=>start+.25*i);
   const yp=rt.call('gaussianProcess',[pts.map(p=>p[0]),pts.map(p=>p[1]),query],query.length,[pts.length],Float64Array);
   lines.push(Array.from(query,(x,i)=>[x,yp[i]]));
  }
  return lines;
 }
}

const coefficients=[-0.6799834966659546,-0.4387170672416687,0.974452793598175,-0.37071192264556885,0.22965213656425476,-0.4768174886703491,-0.46959152817726135,0.03779418021440506,0.5313355922698975,-0.03545526787638664];
const policy={"gat":{"reach":1.2,"temperature":0.5,"smooth":0.35,"continuity":0.65},"gat-range-fit":{"reach":1.2,"temperature":1,"smooth":0.35,"continuity":0.65}};

/** The four-step GAT proposes contacts in both half planes. Each accepted
 * measurement updates a distribution across candidate tangents at the current
 * time. Only the range-fit variant projects the GAT contact through the
 * existing image-source inverse before scoring these candidate tangents. */
export class ConsensusGatGpr extends GatGpr {
  constructor(rt,vehicles,{rangeFit=false}={}) {
    super(rt,vehicles,{rangeFit});
    this.variant='special-gat-consensus';
    this.readoutPolicy=policy[rangeFit?'gat-range-fit':'gat'];
    this.contacts=new ConsensusContacts(rt.data,coefficients,this.readoutPolicy.reach,this.readoutPolicy.temperature);
    this.curves=[];
  }
  acceptPrediction(predictions,owners,graphs) {
    const channels=predictions.length/graphs.length;
    for(let i=0;i<graphs.length;i++){
      const start=i*channels,pred=predictions.slice(start,start+17);
      if(this.rangeFit){
        refineGatContacts(graphs[i],pred.subarray(0,8),this.rt.data);
        refineGatContacts(graphs[i],pred.subarray(8,16),this.rt.data);
      }
      this.contacts.observe(graphs[i],pred);
    }
    this.changed=true;
  }
  estimate() {
    if(this.changed){
      const start=performance.now();
      this.curves=this.contacts.curves(this.rt,this.readoutPolicy);
      this.gprMs+=performance.now()-start;
      this.changed=false;
    }
    return {curves:this.curves.map(line=>line.map(point=>point.slice())),candidates:[]};
  }
}
