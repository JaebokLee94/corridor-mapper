import kernelBytes from './field-kernel.mjs?v=20261208-upper-map-speed';
let checked=false, lib;
function wasmLayer(weights,name,data,dz,dx){
 if(!checked){
   checked=true;
   try{
     const bytes=Uint8Array.from(atob(kernelBytes),c=>c.charCodeAt(0));
     lib=new WebAssembly.Instance(new WebAssembly.Module(bytes)).exports;
   }catch{ /* Reference arithmetic remains available without WebAssembly SIMD. */ }
 }
 if(!lib)return layer(weights,name,data,dz,dx);
 const {shape:[nc,ic,kz,kx],data:k}=weights[name+'.weight'];
 if(nc>12 || ic>12 || kz>5 || kx>5 || data.length!==ic*area)return layer(weights,name,data,dz,dx);
 const b=weights[name+'.bias'].data,mem=lib.memory.buffer;
 new Float32Array(mem,lib.input_ptr(),data.length).set(data);
 new Float64Array(mem,lib.kernel_ptr(),k.length).set(k);
 new Float64Array(mem,lib.bias_ptr(),b.length).set(b);
 lib.field_conv(nc,ic,kz,kx,dz,dx);
 return new Float32Array(mem,lib.output_ptr(),nc*area).slice();
}
// Neural height posterior. All operations are spatial convolutions on accumulated
// past echoes; there is no convolution along observation time. Grid [C,49,101].
const Z=49,X=101,area=Z*X;
const silu=v=>v/(1+Math.exp(-v));
const clamp=(i,hi)=>Math.max(0,Math.min(hi,i));
function layer(w,name,data,dz,dx){
 const {shape:[nc,ic,kz,kx],data:h}=w[name+'.weight'],bias=w[name+'.bias'].data;
 const out=new Float32Array(nc*area);
 for(let o=0;o<nc;o++){
   out.fill(bias[o],o*area,(o+1)*area);
   for(let c=0;c<ic;c++)for(let i=0;i<kz;i++)for(let j=0;j<kx;j++){
     const weight=h[((o*ic+c)*kz+i)*kx+j],shift=(j-(kx-1)/2)*dx;
     for(let z=0;z<Z;z++){
       const p=(c*Z+clamp(z+(i-(kz-1)/2)*dz,Z-1))*X,r=(o*Z+z)*X;
       for(let x=0;x<X;x++)out[r+x]+=weight*data[p+clamp(x+shift,X-1)];
     }
   }
 }
 return out;
}
export function decodeField(f,w,peak) {
 if(!f.base.some(Number.isFinite))return f.base.map(()=>NaN);
 let a=wasmLayer(w,'input',f.data,1,1);for(let i=0;i<a.length;i++)a[i]=silu(a[i]);
 for(const [i,dz,dx] of [[0,1,1],[1,2,2],[2,2,4],[3,1,8]]){
   const residual=wasmLayer(w,'layers.'+i,a,dz,dx);for(let j=0;j<a.length;j++)a[j]+=.6*silu(residual[j]);
 }
 const out=wasmLayer(w,'head',a,1,1);
 return f.base.map((b,x)=>{
   if(!Number.isFinite(b))return NaN;
   let highest=-Infinity,best=0;
   for(let z=0;z<Z;z++){out[z*X+x]-=.028*((z-24)*.5)**2;if(out[z*X+x]>highest){highest=out[z*X+x];best=z;}}
   let q=0,wt=0;for(let z=peak?clamp(best-3,Z-1):0;z<=(peak?clamp(best+3,Z-1):Z-1);z++){
     const p=Math.exp(out[z*X+x]-highest);q+=p*(z-24)*.5;wt+=p;
   }
   return b+q/wt;
 });
}
