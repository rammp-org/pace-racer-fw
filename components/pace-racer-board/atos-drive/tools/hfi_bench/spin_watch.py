# spin_watch.py <secs> <period> cmd... : send cmds, then poll 'enc' every <period> s for <secs>, then stop; print acc/elec/hall
import serial, time, sys, re, os, glob
secs,per=float(sys.argv[1]),float(sys.argv[2]); cmds=sys.argv[3:]
PORT=os.environ.get('PORT') or sorted(glob.glob('/dev/cu.usbmodem*'))[0]
sp=serial.Serial(PORT,115200,timeout=0.05); sp.read(65536)
def cmd(c,wt=0.3):
    sp.write((c+'\n').encode()); t=time.time(); b=b''
    while time.time()-t<wt: b+=sp.read(8192)
    return b.decode(errors='replace')
cmd('sq 1',0.2)
for c in cmds:
    wt=0.3
    if '@' in c: c,wt=c.rsplit('@',1); wt=float(wt)
    print('>',c,'|',cmd(c,wt).strip()[-110:])
t0=time.time()
try:
    while time.time()-t0<secs:
        r=cmd('enc',per); m=re.search(r'acc=(-?[\d.]+)deg rpm=(-?[\d.]+).*elec=(-?[\d.]+)deg.*sec=(-?\d+) steps=(-?\d+)',r)
        if m: print(f'{time.time()-t0:5.2f}s acc {float(m.group(1)):8.1f} rpm {float(m.group(2)):6.2f} elec {float(m.group(3)):6.1f} hall sec {m.group(4)} steps {m.group(5)}',flush=True)
finally:
    print(cmd('stop',0.5).strip()[-60:]); print([l for l in cmd('s',0.4).splitlines() if l.startswith(('#stats','!'))]); sp.close()
