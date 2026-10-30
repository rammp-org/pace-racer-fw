# hrt_run.py <out.npz> <every> <n> cmd[@wait] ... ARM cmd[@wait] ...
# Setup cmds, then ARM = 'enc' + 'cap <every> <n> 5' in ONE write (absolute wheel anchor), then the test cmds; waits for
# the capture, STOPS THE MOTOR, then dumps (never dump while driving). Cap mode 5 rows: enc elec, meas (mod 180), hat.
# Truth = encoder elec + E(mech) (encoder eccentricity model from enc_profile.py, ENCFIX env, default hub profile),
# unless the firmware already corrects the encoder ('ecc' on=1): then the logged enc is the truth and E = 0.
import serial, time, re, sys, os, glob, numpy as np
out,every,n=sys.argv[1],int(sys.argv[2]),int(sys.argv[3]); cmds=sys.argv[4:]
FIX=os.environ.get('ENCFIX','/tmp/hfi/hub/enc_profile_6a.npz'); CAPMODE=int(os.environ.get('CAPMODE','5'))
PORT=os.environ.get('PORT') or sorted(glob.glob('/dev/cu.usbmodem*'))[0]
sp=serial.Serial(PORT,115200,timeout=0.05); sp.read(65536)
def cmd(c,wt=0.3):
    sp.write((c+'\n').encode()); t=time.time(); b=b''
    while time.time()-t<wt: b+=sp.read(8192)
    return b.decode(errors='replace')
import atexit
def _safe():
    try:
        if sp.is_open: sp.write(b'stop\nhrt 0\n'); time.sleep(0.3)
    except Exception: pass
atexit.register(_safe)
cmd('sq 1',0.2); acc0=None; t_arm=None
r=cmd('ecc',0.3); t9=time.time()
while '#ecc' not in r and time.time()-t9<1.5: r+=sp.read(4096).decode(errors='replace')
if 'on=1' in r: FIX=''; print('> firmware ecc on: logged encoder is already corrected',flush=True)
for c in cmds:
    wt=0.3
    if '@' in c: c,wt=c.rsplit('@',1); wt=float(wt)
    if c=='CHECKSEED':
        hrtcmd=[x for x in cmds if x.startswith('hrt ')][-1].split('@')[0]; ok=False
        for tr in range(5):
            r=cmd('hrt',0.4); t9=time.time()
            while not re.search(r'hat=([\d.]+) enc=([\d.]+)',r) and time.time()-t9<2: r+=sp.read(4096).decode(errors='replace')
            m=re.search(r'hat=([\d.]+) enc=([\d.]+)',r)
            if not m: cmd('stop',0.5); cmd('hrt 0',0.3); sp.close(); sys.exit('no hrt reply: stopped')
            dd=abs((float(m.group(1))-float(m.group(2))+180)%360-180)
            print('> CHECKSEED try %d hat-enc %.1f deg'%(tr,dd),flush=True)
            if dd<=30: ok=True; break
            cmd('hrt 0',0.3); cmd(hrtcmd,2.0)
        if not ok: cmd('stop',0.5); cmd('hrt 0',0.3); sp.close(); sys.exit('seed check failed: not driving')
        continue
    if c=='ARM':
        r=cmd(f'enc\ncap {every} {n} {CAPMODE}',wt)
        t9=time.time()
        while 'acc=' not in r and time.time()-t9<3.0: r+=sp.read(4096).decode(errors='replace')
        m=re.search(r'acc=(-?[\d.]+)',r)
        if not m: cmd('stop',0.5); cmd('hrt 0',0.3); sp.close(); sys.exit('no enc reply at ARM: stopped')
        acc0=float(m.group(1)); t_arm=time.time(); print('> ARM acc0 %.2f'%acc0,flush=True); continue
    r=[l for l in cmd(c,wt).splitlines() if l.startswith(('#','!'))]
    print('>',c,'|',(r or [''])[-1][:140],flush=True)
if t_arm: time.sleep(max(0,t_arm+every*n/(20000*(3 if CAPMODE==8 else 1))+0.2-time.time()))
hl=[l for l in cmd('hrt',0.4).splitlines() if l.startswith('#hrt')]
cmd('stop',0.6)
print(hl[-1][:260] if hl else '')
num=r"(-?[\d.]+(?:e-?\d+)?)"
sp.write(b'capdump\n'); t=time.time(); b=b''
while time.time()-t<5+n/100:
    b+=sp.read(65536)
    if b'#capend' in b: break
a=np.array([[float(x) for x in m.groups()] for m in re.finditer(rf"@\d+,{num},{num},{num}",b.decode(errors='replace'))])
st=[l for l in cmd('s',0.5).splitlines() if l.startswith(('#stats','!'))]; print(st); cmd('hrt 0',0.3); sp.close()
if not len(a): sys.exit('no capture')
if CAPMODE!=5: np.savez(out,a=a,every=every,acc0=acc0,mode=CAPMODE); print('saved',len(a),'rows mode',CAPMODE); sys.exit(0)
enc,meas,hat=a[:,0],a[:,1],a[:,2]
mech=acc0-(np.degrees(np.unwrap(np.radians(enc)))-enc[0])/20 if acc0 is not None else np.zeros(len(a))
E=np.zeros(len(a))
if FIX and os.path.exists(FIX):
    d=np.load(FIX); cc=[]
    for k in ('fwd','rev'):
        q=d[k]; th,raw,m=np.radians(q[:,0]),np.radians(q[:,1]),np.radians(q[:,3])
        z=np.exp(1j*(th+np.pi/2-raw)); o=np.angle(z.mean()); e=np.angle(z*np.exp(-1j*o))
        M=np.c_[np.ones_like(m),np.cos(m),np.sin(m),np.cos(2*m),np.sin(2*m),np.cos(3*m),np.sin(3*m)]
        c,*_=np.linalg.lstsq(M,e,rcond=None); cc.append(c[1:])
    cc=np.degrees((cc[0]+cc[1])/2); p=np.radians(mech%360)
    E=cc[0]*np.cos(p)+cc[1]*np.sin(p)+cc[2]*np.cos(2*p)+cc[3]*np.sin(2*p)+cc[4]*np.cos(3*p)+cc[5]*np.sin(3*p)
true=(enc+E)%360
w180=lambda d:(d+90)%180-90; w360=lambda d:(d+180)%360-180
em,eh,eh_raw=w180(meas-true),w360(hat-true),w360(hat-enc)
np.savez(out,a=a,mech=mech,E=E,every=every,acc0=acc0 if acc0 is not None else np.nan)
tt=np.arange(len(a))*every/20000; travel=mech[-1]-mech[0]
print(f'n={len(a)} {tt[-1]:.2f}s wheel {travel:+.1f} deg mech ({travel/max(tt[-1],1e-3)/6:+.1f} rpm) | meas-true mean {em.mean():+.1f} sd {em.std():.1f} | '
      f'hat-true mean {eh.mean():+.1f} sd {eh.std():.1f} p95 {np.percentile(abs(eh-eh.mean()),95):.1f} max|.| {abs(eh).max():.1f} | (vs raw enc: mean {eh_raw.mean():+.1f} sd {eh_raw.std():.1f}) deg elec')
