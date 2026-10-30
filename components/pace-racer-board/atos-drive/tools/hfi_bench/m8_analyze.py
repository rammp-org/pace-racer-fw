# m8_analyze.py npz...: HFI measurement error (cal ns/off, truth = encoder + eccentricity fix) vs TRUE rotor-frame id/iq
import sys, numpy as np
ns=complex(-0.0062,-0.0091); off=np.radians(173.4); FIX='/tmp/hfi/hub/enc_profile_6a.npz'
d=np.load(FIX); cc=[]
for k in ('fwd','rev'):
    q=d[k]; th,raw,m=np.radians(q[:,0]),np.radians(q[:,1]),np.radians(q[:,3])
    z=np.exp(1j*(th+np.pi/2-raw)); o=np.angle(z.mean()); e=np.angle(z*np.exp(-1j*o))
    M=np.c_[np.ones_like(m),np.cos(m),np.sin(m),np.cos(2*m),np.sin(2*m),np.cos(3*m),np.sin(3*m)]
    c,*_=np.linalg.lstsq(M,e,rcond=None); cc.append(c[1:])
cc=np.degrees((cc[0]+cc[1])/2)
def E(phi):
    p=np.radians(phi); return cc[0]*np.cos(p)+cc[1]*np.sin(p)+cc[2]*np.cos(2*p)+cc[3]*np.sin(2*p)+cc[4]*np.cos(3*p)+cc[5]*np.sin(3*p)
def load(f):
    z=np.load(f); a=z['a']; a=a[:len(a)//3*3].reshape(-1,3,3); acc0=float(z['acc0'])
    enc=a[:,0,0]; mech=acc0-(np.degrees(np.unwrap(np.radians(enc)))-enc[0])/20
    th=np.radians((enc+E(mech%360))%360); N=a[:,0,1]+1j*a[:,0,2]; P=a[:,1,0]+1j*a[:,1,1]; If=a[:,2,0]+1j*a[:,2,1]
    ir=If*np.exp(-1j*th); est2=np.angle((N-ns)*P/abs(P))+np.pi; err=np.degrees(np.angle(np.exp(1j*(est2-off-2*th))))/2
    t=np.arange(len(a))*float(z['every'])/20000
    return dict(t=t,th=th,id=ir.real,iq=ir.imag,err=err,P=P,N=N,mech=mech)
if __name__=='__main__':
    for f in sys.argv[1:]:
        D=load(f); print(f.split('/')[-1], 'samples',len(D['t']),'|P| mean %.3f'%abs(D['P']).mean(), 'wheel travel %.0f deg mech'%np.ptp(D['mech']))
        for key,edges in (('id',[-3,-1.5,-0.5,0.5,1.5,2.5,3.5]),('iq',[-2,-1,-0.5,-0.2,0.2,0.5,1,2])):
            x=D[key]; print(f'  by true {key}:')
            for lo,hi in zip(edges[:-1],edges[1:]):
                s=(x>=lo)&(x<hi)
                if s.sum()>=10: print(f'    {key} {lo:+.1f}..{hi:+.1f} A: n {s.sum():4d}  err mean {D["err"][s].mean():+6.1f} sd {D["err"][s].std():5.1f}  (other axis mean {D["iq" if key=="id" else "id"][s].mean():+.2f})')
        A=np.c_[np.ones_like(D['id']),D['id'],D['iq'],D['iq']**2,D['id']**2]; c,*_=np.linalg.lstsq(A,D['err'],rcond=None)
        print('  linear fit err = %.1f %+.1f*id %+.1f*iq %+.1f*iq^2 %+.1f*id^2 deg (resid sd %.1f)'%(*c,(D['err']-A@c).std()))
