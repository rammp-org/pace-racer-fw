# hrt_stats.py npz...: hat/meas vs true (encoder + eccentricity fix) - mod 180 stats and 180-deg branch flips
import sys, numpy as np
for f in sys.argv[1:]:
    d=np.load(f); a=d['a']; t=(a[:,0]+d['E'])%360; ev=float(d['every']); tt=np.arange(len(a))*ev/20000
    eh=(a[:,2]-t+180)%360-180; e180=(eh+90)%180-90; em=(a[:,1]-t+90)%180-90
    br=(abs(eh)>90).astype(int); flips=np.count_nonzero(np.diff(br)); wrong=br.mean()
    mech=d['mech']; rpm=(mech[-1]-mech[0])/tt[-1]/6
    print(f'{f.split("/")[-1]:28s} {tt[-1]:4.1f}s {-rpm:+6.1f} rpm | meas-true sd {em.std():5.1f} | hat-true (mod180) mean {e180.mean():+5.1f} sd {e180.std():5.1f} p95 {np.percentile(abs(e180-e180.mean()),95):5.1f} max {abs(e180).max():5.1f} | branch flips {flips} wrong-branch {100*wrong:4.0f}%')
