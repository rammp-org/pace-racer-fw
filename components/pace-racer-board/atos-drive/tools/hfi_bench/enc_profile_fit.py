# enc_profile_fit.py <npz>: fit offset + encoder error harmonics (vs absolute mech angle) from enc_profile.py data
import sys, numpy as np
d=np.load(sys.argv[1]); res={}
for k in ('fwd','rev'):
    a=d[k]; th,raw,mech=np.radians(a[:,0]),np.radians(a[:,1]),np.radians(a[:,3])
    z=np.exp(1j*(th+np.pi/2-raw)); o=np.angle(z.mean()); e=np.angle(z*np.exp(-1j*o))
    M=np.c_[np.ones_like(mech),np.cos(mech),np.sin(mech),np.cos(2*mech),np.sin(2*mech),np.cos(3*mech),np.sin(3*mech)]
    c,*_=np.linalg.lstsq(M,e,rcond=None); res[k]=(o+c[0],c[1:])
    print(k,'ofs %.1f  harm (deg elec) c1 %+.1f s1 %+.1f c2 %+.1f s2 %+.1f c3 %+.1f s3 %+.1f resid sd %.1f'%(np.degrees(o+c[0])%360,*np.degrees(c[1:]),np.degrees((e-M@c).std())))
o=np.angle(np.exp(1j*res['fwd'][0])+np.exp(1j*res['rev'][0])); cc=(res['fwd'][1]+res['rev'][1])/2
print('OFFSET %.1f deg (half lag %.1f); encoder error E(mech) = offset-relative (rotor - enc), deg elec: c1 s1 c2 s2 c3 s3 = %s'%(np.degrees(o)%360,np.degrees(np.angle(np.exp(1j*(res['fwd'][0]-res['rev'][0]))))/2,' '.join('%+.2f'%x for x in np.degrees(cc))))
print('peak |E| %.1f deg elec'%np.degrees(np.abs(np.c_[np.cos(np.linspace(0,2*np.pi,361)),np.sin(np.linspace(0,2*np.pi,361)),np.cos(2*np.linspace(0,2*np.pi,361)),np.sin(2*np.linspace(0,2*np.pi,361)),np.cos(3*np.linspace(0,2*np.pi,361)),np.sin(3*np.linspace(0,2*np.pi,361))]@cc).max()))
