"""Gate an estimated correction by measured relative deformation (metres).
The threshold is the 90th percentile previously fitted on standard training
scenes. A causal running maximum preserves changes witnessed so far.
"""
import torch
def gain(d,mode):
    if mode=='all':return 1.
    threshold=11.754579544067383
    change=(d-d[:,:1]).square().mean(-1).sqrt().cummax(1).values
    width=threshold*(.15 if mode=='selective' else .25)
    return torch.sigmoid((change-threshold)/width)[...,None]
