from functools import lru_cache
from . import load_weights, DEVICE
import torch

@lru_cache(None)
def get_model(fn,name):
    m=fn().to(DEVICE)
    m.load_state_dict(load_weights('models/'+name+'.pt'))
    return m.eval()
