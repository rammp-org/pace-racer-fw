# ncap.py <out.npy> <vh> <every> <n> <mode 6|7> [extra setup cmds]: hrt running in HOLD (compensated zero), lpfN=1, raw N or P capture
import serial, time, re, sys, os, glob, numpy as np
out,vh,every,n,mode=sys.argv[1],float(sys.argv[2]),int(sys.argv[3]),int(sys.argv[4]),int(sys.argv[5]); extra=sys.argv[6:]
PORT=os.environ.get('PORT') or sorted(glob.glob('/dev/cu.usbmodem*'))[0]
sp=serial.Serial(PORT,115200,timeout=0.05); sp.read(65536)
def cmd(c,wt=0.3):
    sp.write((c+'\n').encode()); t=time.time(); b=b''
    while time.time()-t<wt: b+=sp.read(8192)
    return b.decode(errors='replace')
for c in ['sq 1','hguard 60','hseed enc','th 0','id 0.10','iq 0.107','hrtg 300 30000 0.01 0 1.0 20']+extra: cmd(c,0.2)
cmd(f'hrt {vh} -0.0062 -0.0091 173.4',1.0); cmd(f'cap {every} {n} {mode}',every*n/20000+0.4); cmd('stop',0.5); cmd('hrt 0',0.2)
num=r"(-?[\d.]+(?:e-?\d+)?)"; sp.write(b'capdump\n'); t=time.time(); b=b''
while time.time()-t<30:
    b+=sp.read(65536)
    if b'#capend' in b: break
a=np.array([[float(x) for x in m.groups()] for m in re.finditer(rf"@\d+,{num},{num},{num}",b.decode(errors='replace'))]); np.save(out,a); sp.close()
z=a[:,1]+1j*a[:,2]; fs=20000/every; print(f'n {len(a)} fs {fs:.0f} Hz | mean {z.mean():.4f} |mean| {abs(z.mean()):.4f} rms dev {np.sqrt(np.mean(abs(z-z.mean())**2)):.4f}')
Z=np.fft.fft(z-z.mean()); f=np.fft.fftfreq(len(z),1/fs); p=abs(Z)**2/len(z)
for lo,hi in ((0,2),(2,20),(20,100),(100,400),(400,fs/2)):
    s=(abs(f)>=lo)&(abs(f)<hi); print(f'  |f| {lo:5.0f}-{hi:5.0f} Hz: power {p[s].sum()/len(z):.2e} A^2')
i=np.argsort(p)[-8:][::-1]; print('  top bins Hz:',' '.join('%+.0f(%.1e)'%(f[k],p[k]/len(z)) for k in i))
