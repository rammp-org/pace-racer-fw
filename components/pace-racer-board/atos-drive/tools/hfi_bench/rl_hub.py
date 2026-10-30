# rl_hub.py <V> <ms> <tag> [pre cmds...] [-- post-arm cmds...]
# Phase-A clamp reads INVERTED on this bench (board +I = scope -I): trigger on the falling edge.
# Pre cmds run before arming (e.g. hold the rotor with 'th 0' 'id 1@4'); post-arm cmds run just before 'rl'.
import socket, struct, time, sys, re, os, glob, numpy as np, serial
V,ms,tag=float(sys.argv[1]),int(sys.argv[2]),sys.argv[3]; rest=sys.argv[4:]
pre=rest[:rest.index('--')] if '--' in rest else rest; mid=rest[rest.index('--')+1:] if '--' in rest else []
TRIG_A=float(os.environ.get('TRIG_A','0.8'))
s=socket.create_connection(("192.168.1.101",5555),timeout=20,source_address=("192.168.1.50",0)); f=s.makefile("rb")
def w(c): s.sendall((c+"\n").encode()); time.sleep(0.12)
def q(c): w(c); return f.readline().decode().strip()
def block():
    assert f.read(1)==b"#"; n=int(f.read(1)); ln=int(f.read(n)); d=f.read(ln); f.readline(); return d
w(':RUN'); w(':TRIG:SWE AUTO'); w(':CHAN1:SCAL 0.02'); w(':CHAN1:OFFS 0'); time.sleep(1.0); w(':MEAS:ITEM VAVG,CHAN1'); time.sleep(1.0); v0=float(q(':MEAS:ITEM? VAVG,CHAN1')); print('clamp offset %.2f A'%(v0*100))
PORT=os.environ.get('PORT') or sorted(glob.glob('/dev/cu.usbmodem*'))[0]
sp=serial.Serial(PORT,115200,timeout=0.2); sp.read(65536)
def cmd(c,wt=0.5):
    sp.write((c+'\n').encode()); t=time.time(); b=b''
    while time.time()-t<wt: b+=sp.read(8192)
    return b.decode(errors='replace')
def run(cs):
    for c in cs:
        wt=0.3
        if '@' in c: c,wt=c.rsplit('@',1); wt=float(wt)
        r=cmd(c,wt).strip(); print('>',c,'|',r[-100:] if r else '')
cmd('sq 1',0.2); run(pre)
w(':STOP'); w(':TIM:MODE MAIN'); w(':CHAN1:UNIT VOLT'); w(':CHAN1:PROB 1'); w(':CHAN1:SCAL 0.01'); w(f':CHAN1:OFFS {-v0+0.03:.4f}')
w(':TIM:SCAL 0.002'); w(':TIM:OFFS 0.006'); w(':ACQ:MDEP 100k')
w(':TRIG:MODE EDGE'); w(':TRIG:EDGE:SOUR CHAN1'); w(':TRIG:EDGE:SLOP NEG'); w(f':TRIG:EDGE:LEV {v0-TRIG_A/100:.4f}'); w(':TRIG:SWE SING'); w(':SING'); time.sleep(1.2)
print('armed',q(':TRIG:STAT?'))
e0=cmd('enc',0.2); run(mid); r=cmd(f'rl {V} {ms}',ms/1000+0.6).strip(); e1=cmd('enc',0.25)
ge=lambda t: float(re.search(r'acc=(-?[\d.]+)',t).group(1))
print(r, '| rotor moved %.2f deg mech = %.0f deg elec during step'%(ge(e1)-ge(e0),20*(ge(e1)-ge(e0))))
txt=cmd('capdump',4); rows=np.array([[float(x) for x in m.groups()] for m in re.finditer(r"@\d+,(-?[\d.]+(?:e-?\d+)?),(-?[\d.]+(?:e-?\d+)?),(-?[\d.]+(?:e-?\d+)?)",txt)])
print(cmd('s',0.5).strip().splitlines()[0][:160]); cmd('stop',0.4); sp.close()
ia=rows[:,0]; va=rows[:,2]; on=va>0.5*V; k0=np.argmax(on)
tt=np.arange(len(ia)-k0)*50e-6; y=ia[k0:]
best=None
for tau in np.linspace(0.3e-3,5e-3,471):
    M=np.c_[np.ones_like(tt),-np.exp(-tt/tau)]; c,*_=np.linalg.lstsq(M,y,rcond=None); e=((M@c-y)**2).sum()
    if best is None or e<best[0]: best=(e,tau,c)
iinf=best[2][0]; print(f'board: I_end {ia[-20:].mean():.3f} A, fit I_inf {iinf:.3f} A tau {best[1]*1e3:.2f} ms -> R_eff {V/iinf:.3f} ohm, L {best[1]*V/iinf*1e6:.0f} uH (alpha axis)')
st=q(':TRIG:STAT?'); print('scope',st); out=dict(board=rows,V=V)
if st=='STOP':
    w(':STOP'); w(':WAV:SOUR CHAN1'); w(':WAV:MODE RAW'); w(':WAV:FORM WORD')
    pr=q(':WAV:PRE?').split(','); pts=int(pr[2]); xinc,xorig,xref=map(float,pr[4:7]); yinc,yorig,yref=map(float,pr[7:10])
    codes=[]; got=0
    while got<pts:
        n=min(250000,pts-got); w(f':WAV:STAR {got+1}'); w(f':WAV:STOP {got+n}'); w(':WAV:DATA?'); d=block(); c=struct.unpack('<%dH'%(len(d)//2),d); codes.extend(c); got+=len(c)
    a=-((np.array(codes,float)-yorig-yref)*yinc-v0)*100; t=(xorig+(np.arange(len(a))-xref)*xinc)   # sign-flipped, offset removed
    out.update(st=t,sa=a)
    k=np.argmax(a>0.15*iinf); ts=t[k]-0.1e-3; sel=(t>=ts)
    tb=t[sel]-ts; ab_=a[sel]; bs=max(1,int(50e-6/xinc)); m=len(ab_)//bs; env=ab_[:m*bs].reshape(m,bs).mean(1); te=tb[:m*bs:bs]
    best=None
    for tau in np.linspace(0.3e-3,5e-3,471):
        for t0 in np.arange(0,0.4e-3,0.025e-3):
            x=np.clip(te-t0,0,None); M=np.c_[1-np.exp(-x/tau)]; c,*_=np.linalg.lstsq(M,env,rcond=None); e=((M@c-env)**2).sum()
            if best is None or e<best[0]: best=(e,tau,c[0],t0)
    print(f'scope (sign-flipped): plateau {env[-20:].mean():.3f} A, fit I_inf {best[2]:.3f} A tau {best[1]*1e3:.2f} ms, peak {a.max():.2f} A, ripple p-p {np.ptp(a[(t>ts+0.012)&(t<ts+0.0135)]):.2f} A')
np.savez(f'/tmp/hfi/hub/rl_{tag}.npz',**out)
w(':CHAN1:SCAL 0.02'); w(':CHAN1:OFFS 0'); w(':TRIG:SWE AUTO'); w(':RUN'); s.close()
