# hrt_cal2.py [--fix enc_profile.npz] [--cal ns_re,ns_im,off] scan.json...  -> 'ns_re ns_im off' + angle errors
# Truth = encoder elec (mean of before/after reads), optionally corrected by the encoder error model
# E(mech) = sum c_k cos(k phi) + s_k sin(k phi) (deg elec, rotor - enc) from enc_profile_fit.py; phi = acc mod 360.
# Leave --fix off when the scan ran with the firmware correction on ('ecc' on=1): 'enc' elec is already corrected.
import json, sys, numpy as np
args=sys.argv[1:]; fix=None; cal=None
if '--fix' in args: i=args.index('--fix'); fix=np.load(args[i+1]); del args[i:i+2]
if '--cal' in args: i=args.index('--cal'); cal=[float(x) for x in args[i+1].split(',')]; del args[i:i+2]
def harm():
    d=fix; res={}
    for k in ('fwd','rev'):
        a=d[k]; th,raw,mech=np.radians(a[:,0]),np.radians(a[:,1]),np.radians(a[:,3])
        z=np.exp(1j*(th+np.pi/2-raw)); o=np.angle(z.mean()); e=np.angle(z*np.exp(-1j*o))
        M=np.c_[np.ones_like(mech),np.cos(mech),np.sin(mech),np.cos(2*mech),np.sin(2*mech),np.cos(3*mech),np.sin(3*mech)]
        c,*_=np.linalg.lstsq(M,e,rcond=None); res[k]=c[1:]
    return (res['fwd']+res['rev'])/2
cc=harm() if fix is not None else None
def E(phi_deg):
    if cc is None: return 0.0*np.asarray(phi_deg)
    p=np.radians(phi_deg); return np.degrees(cc[0]*np.cos(p)+cc[1]*np.sin(p)+cc[2]*np.cos(2*p)+cc[3]*np.sin(2*p)+cc[4]*np.cos(3*p)+cc[5]*np.sin(3*p))
r=[x for f in args for x in json.load(open(f))]
def circmean2(a,b): return np.degrees(np.angle(np.exp(1j*np.radians(a))+np.exp(1j*np.radians(b))))
e=np.array([circmean2(x['e0'],x['e1']) for x in r]); acc=np.array([(x['acc0']+x['acc1'])/2 for x in r])
moved=np.array([abs(((x['e1']-x['e0']+180)%360)-180) for x in r])
th=np.radians(e+E(acc%360)); N=np.array([complex(*x['N']) for x in r]); P=np.array([complex(*x['P']) for x in r])
if cal is None:
    c,*_=np.linalg.lstsq(np.c_[np.ones_like(th),np.exp(2j*th)],N,rcond=None); ns=c[0]
    est2=np.angle((N-ns)*P/abs(P))+np.pi; off=np.angle(np.mean(np.exp(1j*(est2-2*th))))
else:
    ns=complex(cal[0],cal[1]); off=np.radians(cal[2]); est2=np.angle((N-ns)*P/abs(P))+np.pi
err=np.degrees(np.angle(np.exp(1j*(est2-off-2*th))))/2
print(f'{ns.real:.4f} {ns.imag:.4f} {np.degrees(off):.1f}')
print(f'n {len(r)} (moved>10deg: {(moved>10).sum()}) | HFI-enc err (deg elec): rms {np.sqrt(np.mean(err**2)):.1f} max {abs(err).max():.1f} mean {err.mean():+.1f} | wheel acc {acc.min():.1f}..{acc.max():.1f} | encfix {"on" if cc is not None else "off"} (E range {E(acc%360).min():+.1f}..{E(acc%360).max():+.1f})')
np.save('/tmp/hfi/hub/last_cal_err.npy',np.c_[np.degrees(th),err,acc])
