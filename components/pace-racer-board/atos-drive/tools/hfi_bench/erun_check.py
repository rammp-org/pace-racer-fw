# erun_check.py <amps> <rpm> <ramp> <settle_s> [tag]: erun, cap mode 0 (mech pos, rpm, iq) at 1 kHz for 3 s, stop, stats
import serial, time, sys, re, os, glob, numpy as np
A,rpm,ramp,settle=map(float,sys.argv[1:5]); tag=sys.argv[5] if len(sys.argv)>5 else 'x'
PORT=os.environ.get('PORT') or sorted(glob.glob('/dev/cu.usbmodem*'))[0]
sp=serial.Serial(PORT,115200,timeout=0.05); sp.read(65536)
def cmd(c,wt=0.3):
    sp.write((c+'\n').encode()); t=time.time(); b=b''
    while time.time()-t<wt: b+=sp.read(8192)
    return b.decode(errors='replace')
num=r"(-?[\d.]+(?:e-?\d+)?)"
cmd('sq 1',0.2); print(cmd(f'erun {A} {rpm} {ramp}',0.2).strip()[-90:]); time.sleep(settle)
cmd('cap 20 3000 0',0.1); time.sleep(3.2); cmd('stop',1.0)
sp.write(b'capdump\n'); t=time.time(); b=b''
while time.time()-t<20:
    b+=sp.read(65536)
    if b'#capend' in b: break
d=np.array([[float(x) for x in m.groups()] for m in re.finditer(rf"@\d+,{num},{num},{num}",b.decode(errors='replace'))])
print([l for l in cmd('s',0.4).splitlines() if l.startswith(('#stats','!'))]); sp.close()
np.save(f'/tmp/hfi/hub/erun_{tag}.npy',d)
pos,r,iq=d[:,0],d[:,1],d[:,2]; v=np.gradient(pos)*1000/6  # deg/ms*1000 = deg/s -> rpm
print(f'erun {A} {rpm}: travel {pos[-1]-pos[0]:+.1f} deg mech in 3 s ({(pos[-1]-pos[0])/3/6:+.2f} rpm) | rpm(filt) mean {r.mean():+.2f} sd {r.std():.2f} | iq mean {iq.mean():+.3f} sd {iq.std():.3f} p95|iq| {np.percentile(abs(iq),95):.2f} A')
