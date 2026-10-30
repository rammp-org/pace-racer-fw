# NOTE: superseded by enc_profile.py. "run" (I/f) puts its current on the q axis, so the rotor sits at th + 90 deg:
# the OFFSET printed here must have 90 deg added (2026-10-30 hub: 184.0 here -> 273.6 true, ecal 265.4 locally).
# ecal_if.py <amps> <rpm> <out.npz>: I/f spin both directions, cap mode 2 (drive th, raw enc elec, iq) over ~1 wheel rev
# each way after the ramp; offset = circular mean of (th - enc) averaged over both directions (lag cancels).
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
T=60/abs(rpm)*1.05; every=max(1,int(T*20000/3000)+1); res={}
for sgn in (1,-1):
    print(cmd(f'run {A} {sgn*rpm} 1',0.3).strip()[-80:]); time.sleep(1.8)
    cmd(f'cap {every} 3000 2',0.1); time.sleep(3000*every/20000+0.3)
    cmd('stop',1.5); d=dump(); res['fwd' if sgn>0 else 'rev']=d
    th,en=np.radians(d[:,0]),np.radians(d[:,1])
    slope=np.polyfit(np.unwrap(th),np.unwrap(en),1)[0]
    o=np.angle(np.mean(np.exp(1j*(th-en))))
    print(f'{"fwd" if sgn>0 else "rev"}: n {len(d)} th travel {np.ptp(np.unwrap(th))*57.3:.0f} deg elec, enc/th slope {slope:+.3f}, ofs {np.degrees(o)%360:.1f}, iq mean {d[:,2].mean():+.2f}, (th-enc) sd {np.degrees(np.std(np.angle(np.exp(1j*(th-en-o))))):.1f}',flush=True)
    time.sleep(1.0)
o=[np.angle(np.mean(np.exp(1j*np.radians(res[k][:,0]-res[k][:,1])))) for k in ('fwd','rev')]
print(f'OFFSET (circ mean fwd/rev) = {np.degrees(np.angle(np.exp(1j*o[0])+np.exp(1j*o[1])))%360:.1f} deg; half lag {np.degrees(np.angle(np.exp(1j*(o[0]-o[1]))))/2:.1f} deg')
np.savez(out,**res); print([l for l in cmd('s',0.4).splitlines() if l.startswith(('#stats','!'))]); sp.close()
