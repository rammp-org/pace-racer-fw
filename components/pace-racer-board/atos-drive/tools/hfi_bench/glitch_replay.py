# glitch_replay.py tick.npy... : offline replay of an fs/8 rotating-injection demod on per-tick alpha-beta captures
# (cap mode 1), with and without a pattern-synchronous glitch rejector (|i[k]-i[k-8]| > thr -> use i[k-8]).
# Reports the 2theta noise (deg elec of theta) after an exponential filter like hrt's lpfN/lpfP.
import sys, numpy as np
def demod(i, a):
    n=len(i); k=np.arange(n); e=np.exp(-2j*np.pi*k/8)
    P=np.convolve(i*e, np.ones(8)/8,'valid'); N=np.convolve(i*np.conj(e), np.ones(8)/8,'valid')   # sliding 1-cycle boxcar
    def lp(x):
        y=np.empty_like(x); s=x[0]
        for j,v in enumerate(x): s+=a*(v-s); y[j]=s
        return y
    return lp(P),lp(N)
def reject(i,thr):
    j=i.copy(); nrej=0
    for k in range(8,len(j)):
        if abs(j[k]-j[k-8])>thr: j[k]=j[k-8]; nrej+=1
    return j,nrej
for f in sys.argv[1:]:
    a=np.load(f); i=a[:,0]+1j*a[:,1]
    for thr in (None,1.5,1.0,0.6):
        x,nr=(i,0) if thr is None else reject(i,thr)
        for al in (0.2/8*8/8, 0.05):   # per-tick alpha (hrt filters per tick)
            P,N=demod(x,al); P,N=P[400:],N[400:]
            th2=np.angle(N*P); d=np.degrees(np.angle(np.exp(1j*(th2-np.angle(np.mean(np.exp(1j*th2)))))))/2
            print(f'{f.split("/")[-1]} thr {str(thr):4s} rej {nr:4d} alpha {al:.3f}: |P| {abs(P).mean():.3f} |N| {abs(N).mean():.4f} theta noise sd {d.std():5.1f} p95 {np.percentile(abs(d),95):5.1f} deg elec')
