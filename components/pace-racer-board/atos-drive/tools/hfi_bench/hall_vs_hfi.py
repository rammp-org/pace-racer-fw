# hall_vs_hfi.py "e01 e05 e12 e23 e34 e45" "c0..c5" npz... : HFI (hrt hat, mod 180) and hall-sector error vs the
# corrected encoder, binned by distance to the nearest hall edge. Edges/centres from hall_edges_fit.py (encoder frame)
# and the hall table. Hall angle = centre of the sector the TRUE angle is in (what a hall drive uses at standstill).
import sys, numpy as np
E=np.array([float(x) for x in sys.argv[1].split()]); C=np.array([float(x) for x in sys.argv[2].split()])
w=lambda d:(d+180)%360-180
eh_all=[];hl_all=[];dist_all=[]
for f in sys.argv[3:]:
    d=np.load(f); a=d['a']; true=(a[:,0]+d['E'])%360; t=np.arange(len(a))*float(d['every'])/20000; m=t>1.0
    eh=(a[:,2]-true+90)%180-90                                      # mod 180: polarity handled separately
    dist=np.min(abs(w(true[:,None]-E[None,:])),axis=1)
    hall=C[np.argmin(abs(w(true[:,None]-C[None,:])),axis=1)]        # nearest centre = the sector the rotor is in
    hl=w(hall-true); eh_all+=list(eh[m]); hl_all+=list(hl[m]); dist_all+=list(dist[m])
eh,hl,dist=map(np.array,(eh_all,hl_all,dist_all)); eh=eh-eh.mean()
print(f'n {len(eh)} | HFI mean removed | bins = distance to nearest hall edge (deg elec)')
print(' bin    |  n   | HFI rms  p95 |  hall rms  max')
for lo in range(0,30,5):
    b=(dist>=lo)&(dist<lo+5)
    if b.sum(): print(f'{lo:2d}-{lo+5:2d}  | {b.sum():4d} | {np.sqrt(np.mean(eh[b]**2)):5.1f} {np.percentile(abs(eh[b]),95):5.1f} | {np.sqrt(np.mean(hl[b]**2)):5.1f} {abs(hl[b]).max():5.1f}')
print(f'all    | {len(eh):4d} | {np.sqrt(np.mean(eh**2)):5.1f} {np.percentile(abs(eh),95):5.1f} | {np.sqrt(np.mean(hl**2)):5.1f} {abs(hl).max():5.1f}')
np.savez('/tmp/hfi/fix/d/hall_vs_hfi.npz',eh=eh,hl=hl,dist=dist)
