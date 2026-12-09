import torch
from .graph import observations, initial_frame
from .infer import predict, model_output

@torch.no_grad()
def adaptive(s,e,theta,n):
    local=model_output('adapt',observations(s,e,n),initial_frame(theta)[0])
    return predict(local,s,'heading',theta,.5)[0]
