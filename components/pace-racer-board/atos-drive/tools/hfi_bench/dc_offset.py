# dc_offset.py: phase-A clamp mean in Hi-Z coast vs HOLD id=iq=0 (true current at a commanded zero)
import socket, time, sys, os, glob, serial, re, numpy as np
s=socket.create_connection(("192.168.1.101",5555),timeout=20,source_address=("192.168.1.50",0)); f=s.makefile("rb")
def w(c): s.sendall((c+"\n").encode()); time.sleep(0.12)
def q(c): w(c); return f.readline().decode().strip()
w(':RUN'); w(':TIM:MODE MAIN'); w(':TRIG:SWE AUTO'); w(':CHAN1:SCAL 0.005'); w(':CHAN1:OFFS 0'); w(':TIM:SCAL 0.01'); w(':MEAS:ITEM VAVG,CHAN1'); time.sleep(1.5)
PORT=os.environ.get('PORT') or sorted(glob.glob('/dev/cu.usbmodem*'))[0]
sp=serial.Serial(PORT,115200,timeout=0.05); sp.read(65536)
def cmd(c,wt=0.3):
    sp.write((c+'\n').encode()); t=time.time(); b=b''
    while time.time()-t<wt: b+=sp.read(8192)
    return b.decode(errors='replace')
def meas(n=8):
    v=[]
    for _ in range(n): time.sleep(0.25); v.append(float(q(':MEAS:ITEM? VAVG,CHAN1'))*100)
    return np.mean(v), np.std(v)
cmd('sq 1',0.2); out=[]
for rep in range(2):
    cmd('stop',0.6); time.sleep(0.5); a=meas()
    cmd('th 0',0.2); cmd('id 0',0.2); time.sleep(1.5); b=meas()   # HOLD at zero targets (rotor may align to the error vector)
    e=re.search(r'elec=([\d.]+)',cmd('enc',0.3)).group(1)
    cmd('stop',0.5)
    print(f'coast {a[0]:+.3f} (sd {a[1]:.3f}) A | HOLD 0 A {b[0]:+.3f} (sd {b[1]:.3f}) A | phase-A true DC = {-(b[0]-a[0]):+.3f} A (clamp inverted) | rotor elec {e}')
w(':CHAN1:SCAL 0.02'); s.close(); sp.close()
