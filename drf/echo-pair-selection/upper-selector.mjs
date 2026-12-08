import models from './upper-pair-weights.mjs?v=20261208-upper-map-speed';
import {createContext} from './candidates.mjs';
import {enrichChoices,updateHits} from './upper-pair-subsets.mjs?v=20261208-upper-map-speed';

const empty=Object.freeze([]);
function predict(row,{mean,scale,model}) {
  const x=row.map((v,k)=>(v-mean[k])/scale[k]);
  if(model.kind==='linear')return x.reduce((s,v,k)=>s+v*model.weights[k],model.intercept);
  let sum=0;
  for(const tree of model.trees){let node=tree[0];while(node[0]>=0)node=tree[x[node[0]]<=node[1]?node[2]:node[3]];sum+=node[1];}
  return model.intercept+model.factor*sum;
}

// Each update returns the measured trajectories for all vehicles and at most ten active pair channels.
// Rank candidate subsets only once per policy interval; intervening frames reuse their index mask.
export function createUpperPairSelector(method,fleet,policy) {
  const ctx=createContext(fleet);const model=models[method];if(!model)throw Error('Unknown upper-wall pair scorer');
  let previous,mask,hits,next=1;
  function select(wire){
    if(wire.t!==next++)throw Error('Expected consecutive measured frames');
    if(fleet===3 && policy.force==='all'){
      select.selectedPairs??=wire.configs.map((_,i)=>i);select.selectedCount=3;select.lastChoice='all3';return wire;
    }
    ctx.observe(wire);hits=updateHits(wire,hits);
    if(!previous||(wire.t-1)%policy.interval===0){
      previous??=ctx.fixedPairs();const choices=enrichChoices(ctx.candidates(previous),wire,hits,fleet,previous);
      let best=-Infinity,choice;
      for(const c of choices){
        const value=predict(c.features,model)-policy.cost*c.pairs.length;
        if(value>best){choice=c;best=value;}
      }
      previous=choice.pairs;select.selectedPairs=previous;select.selectedCount=previous.length;select.lastChoice=choice.name;
      mask=new Uint8Array(wire.configs.length);for(const i of previous)mask[i]=1;
    }
    return previous.length===wire.configs.length?wire:{t:wire.t,configs:wire.configs.map((c,i)=>mask[i]||!c.paths.length?c:{...c,paths:empty})};
  }
  return select;
}
