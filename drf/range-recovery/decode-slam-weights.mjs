// Keep inner weight rows as views of a shared float32 buffer. Loading one of
// the two SLAM modes materializes only the models used by that mode.
export function decodeWeights(layout,base64){
 const binary=atob(base64),bytes=Uint8Array.from(binary,c=>c.charCodeAt(0));
 const littleEndian=new Uint8Array(new Uint32Array([1]).buffer)[0]===1;
 const flat=littleEndian?new Float32Array(bytes.buffer):
   Float32Array.from({length:bytes.length/4},(_,i)=>new DataView(bytes.buffer).getFloat32(i*4,true));
 let at=0;
 function shape(dims,depth){
  const count=dims[depth];
  if(depth===dims.length-1){const row=flat.subarray(at,at+count);at+=count;return row;}
  return Array.from({length:count},()=>shape(dims,depth+1));
 }
 const w=Object.fromEntries(layout.map(([name,dims])=>[name,shape(dims,0)]));
 if(at!==flat.length)throw new Error('SLAM weight dimensions do not match the model');
 return w;
}
