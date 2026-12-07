// Existing GAT backbone. Environment-specific heads use the declared single/dual wall
// setting. In two-wall runs GP histories are independent and every input frame is causal.
import {GatGpr} from './gat-gpr.mjs';
import {modelData,neuralRuntime} from './model-runtime.mjs?v=20261207-gat100';
import {extendTrajectoryDomain} from './trajectory-domain.mjs';

function checkpoint(variant,config) {
  if(variant==='gat-common-mixed-last')return 'mix-pooled-last';
  if(variant==='gat-common-mixed-mlp')return 'mix-pooled-mlp';
  if(variant==='gat-common-mlp')return 'pooled-mlp';
  if(variant==='gat-common-last')return 'pooled-last';
  if(variant==='special-gat-mixed-last')return 'mix-'+config+'-last';
  if(variant==='special-gat-mixed-mlp')return 'mix-'+config+'-mlp';
  if(variant==='special-gat-mlp')return config+'-mlp';
  if(variant==='special-gat-last')return config+'-last';
  if(['gated-hard','gated-soft','gated-all'].includes(variant))return 'gated-both';
  if(['mirror-lower','mirror-pair'].includes(variant))return null;
  throw new RangeError('Unknown 100 m GAT head');
}

/** Current measured (Tx,Rx,range) window -> branch-specific contact in metres.
 * The mixture returns eight contact coordinates per wall and one natural log odds.
 * The mirror fallback reflects around the initial measured fleet mean then translates
 * that mean to y=0 for the upper checkpoint. The inverse acts on each contact. */
export class SidedGat100 extends GatGpr {
  constructor(rt,vehicles,{rangeFit,variant}) {
    super(rt,vehicles,{rangeFit});
    this.variant=variant;
    this.mirror=variant.startsWith('mirror');
    this.children=Array.from({length:variant==='mirror-lower'?1:2},()=>new GatGpr(rt,vehicles,{rangeFit}));
  }
  graphsFor(wire) {
    const {graphs,owners}=super.graphsFor(wire);
    if(this.mirror && this.refY===undefined){
      const observed=new Map();
      for(const c of wire.configs){observed.set(c.i,c.pHat_i[1]);observed.set(c.j,c.pHat_j[1]);}
      this.refY=observed.size?[...observed.values()].reduce((a,v)=>a+v,0)/observed.size:0;
    }
    for(const child of this.children){
      const limits=extendTrajectoryDomain(child.limits,wire.configs);
      if(limits!==child.limits){child.limits=limits;child.changed=true;}
    }
    for(const [key,pair] of this.pairs)if(!pair.children){
      pair.children=this.children.map(child=>{
        const owner={points:[]};child.pairs.set(key,owner);return owner;
      });
    }
    if(!this.mirror)return {graphs,owners};
    const batch=[],indices=[],{mu,sd}=this.rt.data;
    const shift=(this.refY-2*mu[1])/sd[1];
    graphs.forEach((g,i)=>{
      const mirror=g.map(row=>[row[0],shift-row[1],row[2],shift-row[3],row[4],row[5]]);
      batch.push(mirror);indices.push({source:g,pair:owners[i],side:0});
      if(this.children.length===2){batch.push(g);indices.push({source:g,pair:owners[i],side:1});}
    });
    this.maxGraphRows=Math.max(this.maxGraphRows,12*batch.length);
    return {graphs:batch,owners:indices};
  }
  acceptPrediction(pred,owners,graphs) {
    owners.forEach((owner,i)=>{
      if(this.mirror){
        const v=pred.slice(i*8,i*8+8),side=owner.side;
        if(side===0)for(let k=1;k<8;k+=2)v[k]=this.refY-v[k];
        this.children[side].acceptPrediction(v,[owner.pair.children[side]],[owner.source]);
      }else{
        const k=(pred.length/owners.length)*i,odds=pred[k+16],threshold=this.variant==='gated-all'?Infinity:this.variant==='gated-soft'?Math.log(3):0;
        for(let s=0;s<2;s++)if(s===0?odds<=threshold:odds>=-threshold){
          const start=k+8*s;
          this.children[s].acceptPrediction(pred.slice(start,start+8),[owner.children[s]],[graphs[i]]);
        }
      }
    });
  }
  estimate() {
    const curves=this.children.flatMap(child=>child.estimate().curves);
    this.gprMs=this.children.reduce((sum,c)=>sum+c.gprMs,0);
    return {curves,candidates:[]};
  }
}
export async function createGat100({vehicles,rangeFit=false,variant,config,entrance=false}){
  const prefix=entrance?'gat100-entrance-':'gat100-';
  if(variant==='special-gat-consensus'){
    if(!entrance||config!=='both')throw new RangeError('Dual contact consensus requires an entrance two-wall scene');
    const [{ConsensusGatGpr},weights]=await Promise.all([import('./gat-wall-consensus.mjs'),modelData(prefix+'mix-gated-both')]);
    return new ConsensusGatGpr(await neuralRuntime('gat',weights),vehicles,{rangeFit});
  }
  const mixedSide=variant.startsWith('special-gat-mixed-dual-');
  if(mixedSide)variant=variant.endsWith('soft')?'gated-soft':'gated-hard';
  if(variant==='special-gat-mirror')variant=config==='both'?'mirror-pair':'mirror-lower';
  if(variant==='special-gat-dual-hard')variant='gated-hard';
  if(variant==='special-gat-dual-soft')variant='gated-soft';
  if(variant==='special-gat-dual-all')variant='gated-all';
  const tag=mixedSide?'mix-gated-both':checkpoint(variant,config);
  const override=tag?(await modelData(prefix+tag)):undefined;
  const rt=await neuralRuntime('gat',override);
  return /^(mirror|gated)-/.test(variant)?new SidedGat100(rt,vehicles,{rangeFit,variant}):new GatGpr(rt,vehicles,{rangeFit});
}
