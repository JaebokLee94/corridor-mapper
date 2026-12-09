
def gather(z,ix):
    return z.gather(1,ix.view(*ix.shape,*([1]*(z.ndim-2))).expand(-1,-1,*z.shape[2:]))
