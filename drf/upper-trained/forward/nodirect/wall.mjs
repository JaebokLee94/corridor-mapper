import {HoughWall as EchoVotes} from '../../nodirect/wall.mjs?v=20261207-forward';
import {decode,NX,NY,Y0,DY} from '../../nodirect/hough-decode.mjs';
const cells=NX*NY,channels=16;

// Each height likelihood is conditioned on neighboring echo tangencies. Three
// depthwise spatial convolutions apply 3 x 5 kernels with dilations 1, 2 and 4.
// Feature maps are cell-major [101,111,16]. No future echoes enter the grid.
export class HoughWall extends EchoVotes{
 constructor(weights,vehicles){super(weights);this.vehicles=vehicles;}
 curves(){
  const weights=this.w,rows=this.featureRows();let h=new Float32Array(cells*channels);
  for(let i=0;i<cells;i++){
   const height=(Y0+(i%NY)*DY)/25-1;
   for(let k=0;k<channels;k++){const w=weights.enc.w[k];let v=weights.enc.b[k];
    for(let j=0;j<rows.length;j++)v+=w[j]*rows[j][i];
    h[i*channels+k]=Math.max(0,v+height*w[21]);
   }
  }
  for(const [layer,d] of [1,2,4].entries()){
   const depth=weights.depth[layer],mix=weights.mix[layer],depthOut=new Float32Array(h.length);
   for(let x=0;x<NX;x++)for(let y=0;y<NY;y++)depthOut.set(depth.b,(x*NY+y)*channels);
   for(let a=-1;a<=1;a++)for(let b=-2;b<=2;b++){
    const sx=a*d,sy=b*d,kernel=(a+1)*5+b+2;
    const tap=depth.w.map(k=>k[kernel]);
    for(let x=Math.max(0,-sx);x<Math.min(NX,NX-sx);x++){
     for(let y=Math.max(0,-sy);y<Math.min(NY,NY-sy);y++){
      const dest=(x*NY+y)*channels,src=dest+(sx*NY+sy)*channels;
      for(let j=0;j<channels;j++)depthOut[dest+j]+=h[src+j]*tap[j];
     }
    }
   }
   const out=new Float32Array(h.length);
   for(let i=0;i<cells;i++)for(let k=0;k<channels;k++){
    const dest=i*channels,w=mix.w[k];let v=mix.b[k];
    for(let j=0;j<channels;j++)v+=w[j]*depthOut[dest+j];out[dest+k]=h[dest+k]+.5*Math.max(0,v);
   }
   h=out;
  }
  const logits=new Float32Array(cells),last=weights.out;
  for(let i=0;i<cells;i++){let v=last.b[0];for(let j=0;j<channels;j++)v+=last.w[0][j]*h[i*channels+j];logits[i]=v;}
  return this.vehicles===3?decode(logits,1,.15).curves:decode(logits,.2,-.25).curves;
 }
}
