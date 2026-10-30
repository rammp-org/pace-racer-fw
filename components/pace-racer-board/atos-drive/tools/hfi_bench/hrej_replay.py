# hrej_replay.py [tick.npy...] : offline check of the firmware HFI glitch rejector ('hrej') on per-tick captures
# (cap mode 1: i_alpha, i_beta, v_alpha; one fresh phase per tick). Re-implements the firmware exactly:
#  - rejector: per measured phase, prediction = last accepted + the same phase's increment one injection cycle
#    earlier; reject |raw - pred| > thr (use pred), at most MAXRUN consecutive rejects, level jumps never enter the ring;
#  - hrt demod: per-phase one-cycle boxcar on fresh samples, P/N solve, per-tick LPF on P and N, 2theta = arg(N P).
# Reports theta noise (sd of 0.5*arg(N P) about its circular mean) with and without the rejector, the reject count,
# and a synthetic distortion test (clean injection + fundamental steps: must give zero rejects and identical P, N).
import sys, numpy as np
MAXRUN=2
def fresh_labels(ia,ib):
    n=len(ia); fr=np.zeros(n,int)
    for k in range(1,n):
        ca=abs(ia[k]-ia[k-1])>1e-4; cb=abs(ib[k]-ib[k-1])>1e-4
        fr[k]=0 if (ca and not cb) else 1 if (cb and not ca) else 1-fr[k-1]
    return fr
def reject(ia,ib,fr,div,thr):
    """firmware rejector on phases a (0) and b (1); returns cleaned held per-tick values and the reject count.
    inc[t][f] = the accepted per-sample increment of phase f at tick t (0 when f was not fresh). Prediction =
    last accepted + the increment one injection cycle earlier. A rejected sample stores the predicted increment,
    and so does an escape (run exhausted: accept raw): a level jump is fundamental, never learned as pattern."""
    n=len(ia); raw=np.c_[ia,ib]; held=raw.copy(); inc=np.zeros((32,2)); run=[0,0]; nrej=0; acc=raw[0].copy(); seen=[False,False]
    for k in range(n):
        f=fr[k]; v=raw[k,f]; pi=inc[(k-div)&31,f]; inc[k&31]=0
        if not seen[f]: seen[f]=True; acc[f]=v; held[k]=acc; continue
        pred=acc[f]+pi; dv=v-acc[f]
        if thr>0 and k>=div+4 and abs(v-pred)>thr:
            if run[f]<MAXRUN: v=pred; run[f]+=1; nrej+=1
            else: run[f]=0
            dv=pi
        else: run[f]=0
        inc[k&31,f]=dv; acc[f]=v; held[k]=acc
    return held,nrej
def hrt_demod(held,fr,div,lpfp,lpfn):
    n=len(held); M=div//2; k=np.arange(n); ph=2*np.pi*(k%div)/div
    a=[np.exp(-2j*np.pi*f/3) for f in (0,1)]; b=[np.conj(x) for x in a]; inv=1/(a[0]*b[1]-a[1]*b[0])
    rings=[[],[]]; P=N=0; out=[]
    for t in range(n):
        f=fr[t]; rings[f].append(held[t,f]*np.exp(-1j*ph[t])); rings[f]=rings[f][-M:]
        if len(rings[0])==M and len(rings[1])==M:
            c1=2*np.mean(rings[0]); c2=2*np.mean(rings[1])
            Pn=(c1*b[1]-c2*b[0])*inv; Nn=np.conj((a[0]*c2-a[1]*c1)*inv)
            P+=(Pn-P)*lpfp; N+=(Nn-N)*lpfn; out.append((P,N))
    o=np.array(out)[200:]; return o[:,0],o[:,1]
def noise(P,N):
    th2=np.angle(N*P); d=np.degrees(np.angle(np.exp(1j*(th2-np.angle(np.mean(np.exp(1j*th2)))))))/2
    return d.std(),np.percentile(abs(d),95)
files=sys.argv[1:] or ['/tmp/hfi/hub/tick_v5.npy']
for fn in files:
    x=np.load(fn); ia=x[:,0]; ib=(-x[:,0]+np.sqrt(3)*x[:,1])/2; fr=fresh_labels(ia,ib); raw=np.c_[ia,ib]
    for lp in ((0.2,0.2),(0.05,0.05),(0.025,0.025)):
        for thr in (0,1.0,0.6):
            h,nr=reject(ia,ib,fr,8,thr); P,N=hrt_demod(h,fr,8,*lp); sd,p95=noise(P,N)
            print(f'{fn.split("/")[-1]} lpfP {lp[0]} lpfN {lp[1]} thr {thr:3.1f}: rej {nr:3d}/{len(ia)} |P| {abs(P).mean():.4f} |N| {abs(N).mean():.4f} theta sd {sd:5.1f} p95 {p95:5.1f} deg')
# synthetic distortion test: clean fs/8 or fs/16 injection current + noise + fundamental moves, no glitches
rng=np.random.default_rng(1)
for div in (8,16):
    n=6000; k=np.arange(n); L=0.95e-3; Ts=50e-6; vh=5.0; w=2*np.pi/(div*Ts)
    P0=vh/(1j*w*L); th=np.radians(40); Nr=0.128*abs(P0)*np.exp(2j*th)
    i=P0*np.exp(1j*2*np.pi*k/div)+Nr*np.exp(-1j*2*np.pi*k/div)
    # fundamental: 2 A steps through a first-order current loop (tau 1 ms) + a 3 A/ms ramp segment (harsh)
    fund=np.zeros(n,complex); tgt=0
    for t in range(1,n):
        if t==1500: tgt=2.0
        if t==3000: tgt=-2.0j
        if t==4500: tgt=0
        fund[t]=fund[t-1]+(tgt-fund[t-1])*Ts/1e-3
    ramp=np.clip((k-5200)*0.15,0,3.0); fund=fund+ramp*np.exp(1j*1.0)
    fund=fund+1.5*(k>=5800)   # a 1.5 A one-tick level step (faster than any current loop here): escapes, no echo
    i=i+fund
    ia=i.real; ib=(-i.real+np.sqrt(3)*i.imag)/2
    fr=k%2; ia_h=ia.copy(); ib_h=ib.copy()
    for t in range(1,n):   # one phase converted per tick: the other holds
        if fr[t]==0: ib_h[t]=ib_h[t-1]
        else: ia_h[t]=ia_h[t-1]
    ia_h+=rng.normal(0,0.045,n)*(fr==0); ib_h+=rng.normal(0,0.045,n)*(fr==1)
    for t in range(1,n):
        if fr[t]==0: ib_h[t]=ib_h[t-1]
        else: ia_h[t]=ia_h[t-1]
    h0,_=reject(ia_h,ib_h,fr,div,0); h1,nr=reject(ia_h,ib_h,fr,div,1.0)
    P0d,N0d=hrt_demod(h0,fr,div,0.2,0.2); P1d,N1d=hrt_demod(h1,fr,div,0.2,0.2)
    print(f'synthetic fs/{div} (2 A steps tau 1 ms, 0.15 A/tick ramp, 0.045 A noise): rejects {nr}, max |dP| {abs(P1d-P0d).max():.2e} max |dN| {abs(N1d-N0d).max():.2e} A, '
          f'|N|/|P| {abs(N0d).mean()/abs(P0d).mean():.3f}')
    # with glitches injected every 40 ticks
    g=ia_h.copy(); gb=ib_h.copy(); gl=np.arange(100,n,40)
    for t in gl:
        if fr[t]==0: g[t]+=3.5
        else: gb[t]-=3.5
        # the held value persists until the next conversion of that phase (sampler holds the raw)
        if fr[t]==0: g[t+1]=g[t]
        else: gb[t+1]=gb[t]
    h2,nr2=reject(g,gb,fr,div,1.0); hg,_=reject(g,gb,fr,div,0)
    Pg,Ng=hrt_demod(hg,fr,div,0.2,0.2); P2,N2=hrt_demod(h2,fr,div,0.2,0.2)
    print(f'  + 3.5 A glitch every 40 ticks ({len(gl)}): rejects {nr2}, theta sd no-rej {noise(Pg,Ng)[0]:.1f} rej {noise(P2,N2)[0]:.1f} clean {noise(P0d,N0d)[0]:.1f} deg')
