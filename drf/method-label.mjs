// Keep the full name for screen readers and use the short label only when the rendered name wraps.
const labels=[
  [' (Computational Reduction)',''],
  ['EchoSpline-GBDT','ES-GBDT'],
  ['EchoSpline-CNN (Rugged Wall Recovery)','EchoSpline-CNN'],
  ['SLAM (Geometry only · 2 APs · 85 m + LOS)','SLAM · 2 APs · LOS'],
  ['SLAM (Geometry only · 2 APs)','SLAM · 2 APs'],
  ['SLAM (Geometry only)','SLAM · Geometry'],
  ['SLAM (Motion prior)','SLAM · Motion'],
];
export function fitMethodLabel(node){
  const text=node.dataset.fullMethodLabel;
  if(!text || !node.getClientRects().length)return;
  node.textContent=text;
  const range=node.ownerDocument.createRange();range.selectNodeContents(node);
  const lines=range.getClientRects();
  if(lines.length>1 || lines[0] && node.clientWidth>0 && lines[0].width>node.clientWidth+.5){
    for(const [full,short] of labels)node.textContent=node.textContent.replace(full,short);
  }
}
export function setMethodLabel(node,text){
  if(node.dataset.fullMethodLabel===text)return;
  if(labels.some(([full])=>text.includes(full))){
    node.dataset.fullMethodLabel=text;node.textContent=text;
    node.setAttribute('aria-label',text);node.title=text;
    fitMethodLabel(node);
  }else{
    if(node.dataset.fullMethodLabel){
      delete node.dataset.fullMethodLabel;node.removeAttribute('aria-label');node.removeAttribute('title');
    }
    if(node.textContent!==text)node.textContent=text;
  }
}
