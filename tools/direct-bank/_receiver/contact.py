import torch
from .infer import ensemble, model_output, predict
from .graph import observations, initial_frame

@torch.no_grad()
def base(s,e,angle,n):
    inputs=observations(s,e,n)
    h,_=initial_frame(angle)
    state={key:model_output(key,inputs,h) for key in ('headingE','headingF')}
    result=predict(ensemble(state,list(state)),s,'heading',angle,.5)[0]
    return result,[predict(v,s,'heading',angle,.5)[0] for v in state.values()]
