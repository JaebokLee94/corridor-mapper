import torch

def spline(y,ok):
    # Uniform cubic B-spline at integer knots. Preserve unsupported gaps.
    valid=ok&ok.roll(1,1)&ok.roll(-1,1)
    valid[:,[0,-1]]=False
    return torch.where(valid,(y.roll(1,1)+4*y+y.roll(-1,1))/6,y)
