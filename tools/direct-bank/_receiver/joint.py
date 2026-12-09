import torch

def surface(a,r,i,j):
    # a[L,W,N,2]. A recent window of ellipses, each ending at the output frame.
    # Build upper boundary controls around estimated fleet, not simulator domain.
    x=a[:,-1,:,0].mean(-1,True)+a.new_tensor(range(-32,33))*1.25
    p,q=a[:,:,i],a[:,:,j]
    dx,dy=(p-q).unbind(-1)
    mx,my=((p+q)*.5).unbind(-1)
    k=(r.square()-dx.square()-dy.square())*.25
    xx=(k+dx.square()*.25).clamp_min(1e-4)
    u=x[:,None,None]-mx[...,None]
    f=1-u.square()/xx[...,None]
    z=my[...,None]+(.25*dx*dy/xx)[...,None]*u+(.5*r*(k.clamp_min(0)/xx).sqrt())[...,None]*f.clamp_min(0).sqrt()
    valid=(k[...,None]>0)&(f>.04)
    # Ignore unsupported outer columns, avoid bias from large positive outliers.
    count=valid.sum((1,2))
    y=z.masked_fill(~valid,-1e5).flatten(1,2).topk(min(12,z.shape[1]*z.shape[2]),dim=1).values
    pick=((count-1).clamp_min(0).float()*.025).round().long().clamp_max(y.shape[1]-1)
    y=y.gather(1,pick[:,None])[:,0]
    return x,y,count>0

def history(p,r,ids,window):
    # Batched prefix windows, no repetition padding at the start.
    t=p.shape[1]
    s=ids//t
    k=(ids%t)[:,None]+torch.arange(1-window,1,device=p.device)[None]
    y=p[s[:,None],k.clamp_min(0)]
    a=r[s[:,None],k.clamp_min(0),:,0]*(k>=0)[...,None]
    return y,a
