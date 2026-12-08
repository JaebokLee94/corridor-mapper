import weights from './weights.mjs';
import {DirectRefinement} from './refinement.mjs?v=20261209-shared-compute';
// One causal observer per simulation. Every supported upper-wall route uses the
// same fitted parameters; one V1 survey, pair-associated echoes and direct links.
export function createDirectRefinement({vehicles,route}) {
 if(![3,10].includes(vehicles)||!['upper','random','straight'].includes(route)) return null;
 return new DirectRefinement(vehicles,weights);
}
