import {RayVotes} from './ray-votes.mjs';
import {decode,NX,NY,Y0,DY} from './hough-decode.mjs';
const channels=16;

// Depthwise 3x5 correlation, 1x1 mixing, and residual update. Spatial arrays
// are [width,height,16] in metres on the full grid, or in 3 x 1.65 m cells.
function layer(state,w,h,d,depth,mix){
 const dw=new Float32Array(state.length),out=new Float32Array(state.length);
 for(let i=0;i<w*h;i++)dw.set(depth.b,i*channels);
 for(let a=-1;a<=1;a++)for(let b=-2;b<=2;b++){
  const sx=a*d,sy=b*d,tap=depth.w.map(row=>row[(a+1)*5+b+2]);
  for(let x=Math.max(0,-sx);x<Math.min(w,w-sx);x++)for(let y=Math.max(0,-sy);y<Math.min(h,h-sy);y++){
   const dst=(x*h+y)*channels,src=dst+(sx*h+sy)*channels;
   for(let j=0;j<channels;j++)dw[dst+j]+=state[src+j]*tap[j];
  }
 }
 for(let i=0;i<w*h;i++)for(let k=0;k<channels;k++){
  const dst=i*channels,row=mix.w[k];let v=mix.b[k];
  for(let j=0;j<channels;j++)v+=row[j]*dw[dst+j];out[dst+k]=state[dst+k]+.5*Math.max(0,v);
 }
 return out;
}

function pool(state){
 const w=Math.ceil(NX/3),h=Math.ceil(NY/3),out=new Float32Array(w*h*channels);
 for(let x=0;x<NX;x++)for(let y=0;y<NY;y++){
  const a=(x*NY+y)*channels,cx=Math.floor(x/3),cy=Math.floor(y/3),b=(cx*h+cy)*channels;
  const count=Math.min(3,NX-3*cx)*Math.min(3,NY-3*cy);
  for(let k=0;k<channels;k++)out[b+k]+=state[a+k]/count;
 }
 return out;
}

export class HoughWall extends RayVotes{
 constructor(weights,vehicles){super(weights);this.vehicles=vehicles;}
 curves(){
  const weights=this.w,rows=this.featureRows(),cells=NX*NY;let state=new Float32Array(cells*channels);
  for(let i=0;i<cells;i++){
   const height=(Y0+(i%NY)*DY)/25-1;
   for(let k=0;k<channels;k++){const row=weights.enc.w[k];let v=weights.enc.b[k];
    for(let j=0;j<rows.length;j++)v+=row[j]*rows[j][i];
    state[i*channels+k]=Math.max(0,v+height*row[rows.length]);
   }
  }
  const apply=(s,w,h,d,i)=>layer(s,w,h,d,weights.depth[i],weights.mix[i]);
  if(weights.depth.length===5){
   const w=Math.ceil(NX/3),h=Math.ceil(NY/3);let coarse=pool(state);
   for(const [i,d] of [1,2,4].entries())coarse=apply(coarse,w,h,d,i);
   state=apply(state,NX,NY,1,3);
   for(let x=0;x<NX;x++)for(let y=0;y<NY;y++){
    const a=(x*NY+y)*channels,b=(Math.floor(x/3)*h+Math.floor(y/3))*channels;
    for(let k=0;k<channels;k++)state[a+k]+=coarse[b+k];
   }
   state=apply(state,NX,NY,1,4);
  }else{
   for(const [i,d] of [1,2,4].entries())state=apply(state,NX,NY,d,i);
  }
  const logits=new Float32Array(cells),last=weights.out;
  for(let i=0;i<cells;i++){let v=last.b[0];for(let j=0;j<channels;j++)v+=last.w[0][j]*state[i*channels+j];logits[i]=v;}
  const [smooth,cut]=weights.threshold[this.vehicles];
  return decode(logits,smooth,cut).curves;
 }
}
