# enc_profile.py <amps> <rpm> <out.npz>: I/f spin both ways, cap mode 2 (th, raw enc elec, iq), anchored to absolute
# encoder count by an 'enc' sent in the same write as 'cap'. I/f current is on q: rotor = th + 90 -/+ lag.
# Fits (th + 90 - raw) vs absolute mech angle: mean = offset, direction-common harmonics = encoder error vs rotor.
import serial, time, sys, re, os, glob, numpy as np
A,rpm,out=float(sys.argv[1]),float(sys.argv[2]),sys.argv[3]
PORT=os.environ.get('PORT') or sorted(glob.glob('/dev/cu.usbmodem*'))[0]
sp=serial.Serial(PORT,115200,timeout=0.05); sp.read(65536)
def cmd(c,wt=0.3):
    sp.write((c+'\n').encode()); t=time.time(); b=b''
    while time.time()-t<wt: b+=sp.read(8192)
    return b.decode(errors='replace')
num=r"(-?[\d.]+(?:e-?\d+)?)"
def dump():
    sp.write(b'capdump\n'); t=time.time(); b=b''
    while time.time()-t<20:
        b+=sp.read(65536)
        if b'#capend' in b: break
    return np.array([[float(x) for x in m.groups()] for m in re.finditer(rf"@\d+,{num},{num},{num}",b.decode(errors='replace'))])
cmd('sq 1',0.2); cmd('ho 9999 9000 1',0.2)
T=60/abs(rpm)*1.08; every=max(1,int(T*20000/3000)+1); res={}
for sgn in (1,-1):
    cmd(f'run {A} {sgn*rpm} 1',0.3); time.sleep(1.8)
    r=cmd(f'enc\ncap {every} 3000 2',0.3); cnt=int(re.search(r'cnt=(\d+)',r).group(1))
    time.sleep(3000*every/20000+0.2); cmd('stop',1.5); d=dump()
    # absolute mech (deg, encoder frame, gear -1: raw elec = -20*mech): mech0 from cnt, refined to the first sample's raw elec
    mech_cnt=cnt*360/16384; raw=np.unwrap(np.radians(d[:,1]))
    m_rel=-np.degrees(raw-raw[0])/20; k=np.round((-(d[0,1])/20 - mech_cnt)/18.0)   # -raw0/20 + 18k = mech0
    mech0=-(d[0,1])/20 - 18.0*k
    res[('fwd' if sgn>0 else 'rev')]=np.c_[d, mech0+m_rel]
    print(f'{"fwd" if sgn>0 else "rev"}: cnt {cnt} mech_cnt {mech_cnt:.1f} mech0 {mech0:.1f} (diff {((mech0-mech_cnt+180)%360)-180:+.2f}) span {np.ptp(m_rel):.0f} deg mech',flush=True)
    time.sleep(1.0)
np.savez(out,**{k:v for k,v in res.items()})
for k,a in res.items():
    th,raw,mech=np.radians(a[:,0]),np.radians(a[:,1]),np.radians(a[:,3])
    e=np.angle(np.exp(1j*(th+np.pi/2-raw)))
    M=np.c_[np.ones_like(mech)]+0; M=np.c_[np.cos(e*0)]  # placeholder
    z=np.exp(1j*(th+np.pi/2-raw)); o=np.angle(z.mean()); e=np.angle(z*np.exp(-1j*o))
    M=np.c_[np.ones_like(mech),np.cos(mech),np.sin(mech),np.cos(2*mech),np.sin(2*mech),np.cos(3*mech),np.sin(3*mech)]
    c,*_=np.linalg.lstsq(M,e,rcond=None); res[k+'_c']=c; res[k+'_o']=o
    print(k,'ofs %.1f  harm (deg elec) c1 %+.1f s1 %+.1f c2 %+.1f s2 %+.1f c3 %+.1f s3 %+.1f resid sd %.1f'%(np.degrees(o+c[0])%360,*np.degrees(c[1:]),np.degrees((e-M@c).std())))
o=np.angle(np.exp(1j*(res['fwd_o']+res['fwd_c'][0]))+np.exp(1j*(res['rev_o']+res['rev_c'][0])))
cc=(res['fwd_c'][1:]+res['rev_c'][1:])/2
print('OFFSET %.1f deg; encoder error model (deg elec, add to rotor angle to get encoder reading):'%(np.degrees(o)%360), ' '.join('%+.2f'%x for x in np.degrees(cc)))
np.savez(out,**{k:v for k,v in res.items()},ofs=np.degrees(o)%360,harm=np.degrees(cc))
