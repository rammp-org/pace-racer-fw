# xrun_summary.py npz... : hrt_run.py cap-mode-5 xrun logs -> held time (until |hat-true| > 60), hat-true mean/sd/max
# (guard rule: > 60 deg for 10 ms) after the 2 s ramp, and wheel speed ripple (rpm sd from the encoder over 50 ms windows, t > 3 s).
import sys, numpy as np
for f in sys.argv[1:]:
    d=np.load(f); a=d['a']; ev=float(d['every']); t=np.arange(len(a))*ev/20000
    true=(a[:,0]+d['E'])%360; eh=(a[:,2]-true+180)%360-180
    o=abs(eh)>60; k=max(1,int(np.ceil(200/ev))); run=np.convolve(o,np.ones(k),"valid")>=k   # guard: >60 deg for 10 ms
    lost=np.where(run)[0]; held=t[lost[0]] if len(lost) else t[-1]
    m=t>3.0; mm=m&(t<held)
    w=max(1,int(round(0.05*20000/ev))); mech=d['mech']; rpm=-(mech[w:]-mech[:-w])/(w*ev/20000)/6   # sign: drive frame (gear -1)
    rs=rpm[(t[:-w]>3)&(t[:-w]<held-0.1)]
    print(f'{f.split("/")[-1]:32s} held {held:5.2f} s | hat-true mean {eh[mm].mean():+5.1f} sd {eh[mm].std():5.1f} max {abs(eh[mm]).max() if mm.any() else np.nan:5.1f} | '
          f'rpm mean {rs.mean() if len(rs) else np.nan:+5.2f} sd {rs.std() if len(rs) else np.nan:4.2f}')
