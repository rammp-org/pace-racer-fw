# enc_scan2.py <Vh> <Ialign> <ms> <step> <out.json> [span_deg=360] [div=8]
# Encoder-truth saliency scan for a FREE hub wheel: align at th A with Ialign on d, release into a compensated zero
# (th 0 + id/iq = COMP env "cd,cq": the sense-offset residual otherwise drags the free wheel), read enc (elec + acc),
# hrot, read enc again. Fits N = Ns + Nr e^{j2th} (+ harmonics) like enc_scan.py.
import serial, time, re, sys, os, glob, numpy as np, cmath, math, json
vh=float(sys.argv[1]); ia=float(sys.argv[2]); ms=int(sys.argv[3]); step=float(sys.argv[4]); out=sys.argv[5]
span=float(sys.argv[6]) if len(sys.argv)>6 else 360.0; div=int(sys.argv[7]) if len(sys.argv)>7 else 8
cd,cq=map(float,os.environ.get('COMP','0.10,0.107').split(','))
PORT=os.environ.get('PORT') or sorted(glob.glob('/dev/cu.usbmodem*'))[0]
sp=serial.Serial(PORT,115200,timeout=0.05); sp.read(65536)
def cmd(c,wait=1.0):
    sp.write((c+'\n').encode()); t=time.time(); b=b''
    while time.time()-t<wait: b+=sp.read(8192)
    return b.decode(errors='replace')
num=r"(-?[\d.]+(?:e-?\d+)?)"
def capdump():
    return [[float(x) for x in m.groups()] for m in re.finditer(rf"@\d+,{num},{num},{num}",cmd('capdump',1.2))]
def enc():
    t=cmd('enc',0.25); m=re.search(r"acc=(-?[\d.]+)deg.*elec=(-?[\d.]+)deg",t)
    return float(m.group(1)), float(m.group(2))
cmd('sq 1',0.2); cmd('dtc 0',0.2)
res=[]; A0=float(os.environ.get('A0','0'))
for A in np.arange(A0,A0+span,step):
    cmd(f'th {A%360}',0.15); cmd(f'id {ia}',1.2); cmd('id 0',0.03); cmd('th 0',0.03); cmd(f'id {cd}',0.03); cmd(f'iq {cq}',0.3)
    acc0,e0=enc()
    cmd(f'hrot {vh} {ms} {div}',0.15); time.sleep(ms/1000+0.25)
    rows=capdump(); acc1,e1=enc()
    if len(rows)<4: print('short',A); continue
    P=complex(*rows[2][:2]); N=complex(*rows[3][:2]); Pab=complex(*rows[0][:2]); Nab=complex(*rows[1][:2])
    res.append(dict(A=float(A),e0=e0,e1=e1,acc0=acc0,acc1=acc1,P=[P.real,P.imag],N=[N.real,N.imag],Pab=[Pab.real,Pab.imag],Nab=[Nab.real,Nab.imag]))
    print(f'th {A:6.1f} enc {e0:6.1f}->{e1:6.1f} acc {acc0:8.2f} |P| {abs(P):.4f} |N| {abs(N):.4f} 2th {(math.degrees(cmath.phase(N)+cmath.phase(P))+180)%360:6.1f}',flush=True)
cmd('stop',0.4)
print([l for l in cmd('s',0.4).splitlines() if l.startswith(('#stats','!'))])
json.dump(res,open(out,'w')); sp.close()
th=np.radians([(r['e0']+r['e1'])/2 if abs(((r['e1']-r['e0']+180)%360)-180)<20 else r['e0'] for r in res]); N=np.array([complex(*r['N']) for r in res]); P=np.array([complex(*r['P']) for r in res])
M=np.c_[np.ones_like(th),np.exp(2j*th)]; c,*_=np.linalg.lstsq(M,N,rcond=None)
print(f'fit N = Ns + Nr e^(j2th): |Ns| {abs(c[0]):.4f} |Nr| {abs(c[1]):.4f} |Nr|/|P| {abs(c[1])/abs(P).mean():.3f} resid rms {np.sqrt(np.mean(abs(N-M@c)**2)):.4f} |P| mean {abs(P).mean():.4f} sd {abs(P).std():.4f}')
for k in (1,2,4,6):
    Mk=np.c_[np.ones_like(th),np.exp(1j*k*th),np.exp(-1j*k*th)]; ck,*_=np.linalg.lstsq(Mk,N,rcond=None)
    print(f'  harmonic {k}: |+| {abs(ck[1]):.4f} |-| {abs(ck[2]):.4f}')
