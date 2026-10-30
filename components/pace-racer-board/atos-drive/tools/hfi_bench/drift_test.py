# drift_test.py <A_align> <cd> <cq> <vh> <n>: align at A (id 3), release, set th 0 + (id,iq)=(cd,cq) compensation, n x hrot vh 800, enc each
import serial, time, sys, re, os, glob
A,cd,cq,vh,n=float(sys.argv[1]),float(sys.argv[2]),float(sys.argv[3]),float(sys.argv[4]),int(sys.argv[5])
PORT=os.environ.get('PORT') or sorted(glob.glob('/dev/cu.usbmodem*'))[0]
sp=serial.Serial(PORT,115200,timeout=0.05); sp.read(65536)
def cmd(c,wt=0.3):
    sp.write((c+'\n').encode()); t=time.time(); b=b''
    while time.time()-t<wt: b+=sp.read(8192)
    return b.decode(errors='replace')
el=lambda: float(re.search(r'elec=([\d.]+)',cmd('enc',0.25)).group(1))
cmd('sq 1',0.1); cmd(f'th {A}',0.2); cmd('id 3',1.5); e=[el()]
cmd('id 0',0.05); cmd('th 0',0.05); cmd(f'id {cd}',0.05); cmd(f'iq {cq}',0.3); e.append(el())
for k in range(n):
    cmd(f'hrot {vh} 800 8',1.15); e.append(el())
cmd('stop',0.3); sp.close()
print(f'align {A} comp ({cd},{cq}) Vh {vh}: elec', ' '.join('%.0f'%x for x in e), '| drift %.0f deg'%(((e[-1]-e[0]+180)%360)-180))
