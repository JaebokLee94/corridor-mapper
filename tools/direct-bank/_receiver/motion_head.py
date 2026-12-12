"""Rigid-pose correction for the released causal Direct receiver, with optional diagnostic arms.
Inputs: world p[B,T,N,2], d[B,T,P], r[B,T,P,6] and the measured V1 start heading h[B].
Facet updates live in the heading frame. The dwell update then acts on the corrected poses.
"""
if __package__:
    from . import factor,dwell
else:
    import factor,dwell

def apply(p,d,r,h,settings):
    if p.size(1)<2:return p
    geometry=settings.get('factor')
    if geometry:
        z,x=factor.proposals(factor.scans(p,d,r,h),geometry['mode'])
        delta=factor.correction(z,x,geometry)
        p=factor.apply_delta(p,settings['factor_scale']*delta,h)
    dwell_settings=settings.get('dwell')
    if dwell_settings:p=dwell.apply(p,d,r,h,dwell_settings)
    return p
