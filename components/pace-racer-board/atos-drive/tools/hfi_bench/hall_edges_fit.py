# hall_edges_fit.py fwd.npz rev.npz [hcal c0..c5] : hall edges vs the (firmware-corrected) encoder electrical angle
# from hall_edges.py polls. Edge = circular midpoint of the two samples around a sector change. Prints each edge per
# direction (mean, sd, n), the hysteresis, sector centres from the direction-averaged edges, and the hcal table delta.
import sys, numpy as np
def edges(f):
    a=np.load(f)['a']; e=a[:,1]; s=a[:,2].astype(int); out={}
    for k in range(1,len(a)):
        if s[k]!=s[k-1]:
            m=np.degrees(np.angle(np.exp(1j*np.radians(e[k]))+np.exp(1j*np.radians(e[k-1]))))%360
            step=abs((e[k]-e[k-1]+180)%360-180); key=tuple(sorted((s[k-1],s[k])))
            out.setdefault(key,[]).append((m,step))
    return out
cm=lambda d: np.degrees(np.angle(np.mean(np.exp(1j*np.radians(d)))))%360
w=lambda d:(d+180)%360-180
F,R=edges(sys.argv[1]),edges(sys.argv[2]); keys=sorted(set(F)|set(R)); E={}
print('edge (sectors) | fwd mean sd n | rev mean sd n | hysteresis fwd-rev | sample step')
for k in keys:
    f=np.array(F.get(k,[(np.nan,np.nan)])); r=np.array(R.get(k,[(np.nan,np.nan)]))
    fm,rm=cm(f[:,0]),cm(r[:,0]); E[k]=cm(np.r_[f[:,0],r[:,0]])
    sd=lambda x: np.degrees(np.sqrt(-2*np.log(abs(np.mean(np.exp(1j*np.radians(x)))))))
    print(f'{k} | {fm:6.1f} {sd(f[:,0]):4.1f} {len(f):2d} | {rm:6.1f} {sd(r[:,0]):4.1f} {len(r):2d} | {w(fm-rm):+5.1f} | {np.nanmean(np.r_[f[:,1],r[:,1]]):.1f}')
cen={}
for s in range(6):
    b=[E[k] for k in E if s in k]
    if len(b)==2: cen[s]=cm(b)  # midpoint of the two bounding edges (the shorter arc)
    else: cen[s]=np.nan
    if len(b)==2 and abs(w(b[0]-b[1]))>180: cen[s]=(cen[s]+180)%360
print('sector centres from edges (deg elec):',' '.join(f'{s}={cen[s]:.1f}' for s in range(6)))
print('sector widths:',' '.join(f'{s}={abs(w(np.diff([E[k] for k in E if s in k])[0])):.1f}' for s in range(6) if len([k for k in E if s in k])==2))
if len(sys.argv)>=9:
    h=[float(x) for x in sys.argv[3:9]]; d=[w(h[s]-cen[s]) for s in range(6)]
    print('hcal - edge centres:',' '.join(f'{x:+.1f}' for x in d),f'| mean {np.mean(d):+.1f} sd {np.std(d):.1f}')
