// Trained tensors are little-endian float32. Browsers and Node both expose
// atob. Restore ordinary arrays once when this mode is selected.
export function unpack(layout, encoded){
 const bytes=Uint8Array.from(atob(encoded),c=>c.charCodeAt(0)),data=new DataView(bytes.buffer);
 function tensor(item,dim,cursor){
  if(dim===item.s.length){const number=data.getFloat32(cursor.value*4,true);cursor.value++;return number;}
  return Array.from({length:item.s[dim]},()=>tensor(item,dim+1,cursor));
 }
 const visit=v=>{
  if(v===null||typeof v!=='object')return v;
  if(Object.hasOwn(v,'a')&&Object.hasOwn(v,'s'))return tensor(v,0,{value:v.a});
  return Array.isArray(v)?v.map(visit):Object.fromEntries(Object.entries(v).map(([k,item])=>[k,visit(item)]));
 };
 return visit(layout);
}
