# tickcap.py <out.npy> <vh>: hrt running in HOLD (compensated zero), per-tick capture (mode 1: i_alpha, i_beta, v_alpha), 3000 ticks
import serial, time, re, sys, os, glob, numpy as np
out,vh=sys.argv[1],float(sys.argv[2])
PORT=os.environ.get('PORT') or sorted(glob.glob('/dev/cu.usbmodem*'))[0]
sp=serial.Serial(PORT,115200,timeout=0.05); sp.read(65536)
def cmd(c,wt=0.3):
    sp.write((c+'\n').encode()); t=time.time(); b=b''
    while time.time()-t<wt: b+=sp.read(8192)
    return b.decode(errors='replace')
for c in ['sq 1','hguard 60','hseed enc','th 0','id 0.10','iq 0.107','hrtg 300 30000 0.2 0 0.2 20']: cmd(c,0.2)
cmd(f'hrt {vh} -0.0062 -0.0091 173.4',1.0); cmd('cap 1 3000 1',0.6); cmd('stop',0.5); cmd('hrt 0',0.2)
num=r"(-?[\d.]+(?:e-?\d+)?)"; sp.write(b'capdump\n'); t=time.time(); b=b''
while time.time()-t<30:
    b+=sp.read(65536)
    if b'#capend' in b: break
a=np.array([[float(x) for x in m.groups()] for m in re.finditer(rf"@\d+,{num},{num},{num}",b.decode(errors='replace'))]); np.save(out,a); sp.close()
i=a[:,0]+1j*a[:,1]; v=a[:,2]; n=len(i)
# v_alpha pattern phase: find k0 so that v ~ Vh cos(2pi (k-k0)/8)
k=np.arange(n); best=max(range(8),key=lambda k0: np.dot(v,np.cos(2*np.pi*(k-k0)/8)))
ph=(k-best)%8; pat=np.array([i[ph==m].mean() for m in range(8)]); res=i-pat[ph]
print(f'n {n} | v_alpha amp {np.ptp(v)/2:.2f} V pattern phase {best} | injected-current pattern |.| ' + ' '.join('%.3f'%abs(p) for p in pat))
print(f'residual rms {np.sqrt(np.mean(abs(res)**2)):.4f} A; v_alpha deviation from ideal: max {np.max(abs(v-vh*np.cos(2*np.pi*ph/8))):.3f} V')
R=np.fft.fft(res); f=np.fft.fftfreq(n,1/20000); p=abs(R)**2/n**2
top=np.argsort(p)[-12:][::-1]; print('residual top lines (Hz, A rms):',' '.join('%+.0f:%.3f'%(f[j],np.sqrt(p[j])) for j in top))
# per-20-tick fold (1 kHz) of residual magnitude
fold=np.array([np.sqrt(np.mean(abs(res[(k%20)==m])**2)) for m in range(20)]); print('residual rms by tick mod 20:',' '.join('%.3f'%x for x in fold))
dv=np.abs(v-vh*np.cos(2*np.pi*ph/8)); bad=np.where(dv>0.1*vh)[0]; print('ticks with v_alpha off-pattern:',len(bad), 'first:',bad[:20], 'diffs:',np.diff(bad)[:20])
