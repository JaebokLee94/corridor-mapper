// On a 100 m upper wall, record the upper envelope of measured ellipses near each
// public x coordinate. The envelope is evidence for a surface, not a wall label.
const clamp=(v,a,b)=>Math.min(b,Math.max(a,v));
export class UpperPatchEvidence {
 constructor(){this.top=new Float64Array(101).fill(-Infinity);this.count=new Uint32Array(101);}
 observe(wire){
  for(const {paths,pHat_i:p,pHat_j:q} of wire.configs){
   if(!paths.length)continue;
   const rho=Math.min(...paths.map(z=>z.dHat)),dx=p[0]-q[0],dy=p[1]-q[1],b=(rho*rho-dx*dx-dy*dy)/4;
   if(b<=0||rho<=0)continue;
   const xx=b+dx*dx/4,xy=dx*dy/4,yy=b+dy*dy/4,cx=(p[0]+q[0])/2,cy=(p[1]+q[1])/2;
   const radius=Math.sqrt(xx),height=Math.sqrt(Math.max(0,yy-xy*xy/xx));
   for(let x=Math.max(0,Math.ceil(cx-radius));x<=Math.min(100,Math.floor(cx+radius));x++){
    const d=x-cx,z=cy+xy/xx*d+height*Math.sqrt(Math.max(0,1-d*d/xx));
    this.top[x]=Math.max(this.top[x],z);this.count[x]++;
   }
  }
 }
 features(row,n){
  const [x,y]=row.center,k=clamp(Math.round(x),0,100),top=this.top[k],valid=Number.isFinite(top);
  const diff=i=>{const v=this.top[clamp(k+i,0,100)];return valid&&Number.isFinite(v)?(v-top):0;};
  return [n/10,x/100,y/24,Math.cos(2*row.phi),Math.sin(2*row.phi),row.sg*row.kappa*3,row.ell/4,
    +valid,valid?(top-y)/5:0,Math.log1p(this.count[k])/9,diff(-4)/4,diff(-1),diff(1),diff(4)/4,
    row.selectionLogit/16,Math.log1p(row.n_matched)/4,Math.log1p(row.n_active)/4,row.nobs/100,
    row.qualified_matched/(row.qualified_active+1),row.cov[0][0],row.cov[1][1],row.side].map(v=>clamp(v,-7,7));
 }
}
import weights from './models/wmp-patch-20261208.mjs?v=20261208-upper-map-speed';
const clip=(x,a,b)=>Math.max(a,Math.min(b,x));
function predict(features,model){
 let h=features.map((x,i)=>clip((x-model.mean[i])/model.std[i],-7,7));
 for(const [k,layer] of model.layers.entries()){
  h=layer.w.map((row,i)=>{let z=layer.b[i];for(let j=0;j<row.length;j++)z+=row[j]*h[j];return k<2?Math.tanh(z):z;});
 }
 return h;
}
function adjust(row,delta,threshold,{blend=0,gate=null,offset=0}={}){
 if(!row.eligible)return row;
 const status=row.selectionLogit>=threshold+offset && (gate===null || delta[2]>=gate)?'supported':row.originalStatus==='contradicted'?'contradicted':'pending';
 const adjusted={...row,status,reason:status===row.status?row.reason:status==='supported'?'local range matches and calibrated patch evidence passed':'insufficient calibrated patch evidence'};
 if(blend && status==='supported'){
  adjusted.center=[row.center[0],row.center[1]+blend*clip(delta[0],-5,5)];
  adjusted.phi=row.phi+blend*clip(delta[1],-.45,.45);
 }
 return adjusted;
}

// Apply only after the tracker has collected two qualified range matches.
export function upperPatchRows(rows,evidence,n,threshold,model=weights,options={blend:1,gate:0,offset:-1}){
 return rows.map(row=>row.eligible?adjust(row,predict(evidence.features(row,n),model),threshold,options):row);
}
