# hall_edges.py <out.npz> <secs> cmd[@wait]... : poll 'hrt' + 'enc' together (one write) as fast as the console
# answers while the setup commands run a slow motion, then 'stop'. Rows: t, enc elec (firmware-corrected when
# 'ecc' is on), hall sector, hrt hat, hrt meas, acc. Used for hall edges vs the encoder and HFI vs hall near edges.
# POLL=enc polls 'enc' only (hat/meas = nan): use it whenever hrt injects. Heavy console traffic while injecting
# coincided with 12.5-13 ms sampler-ISR gaps (frozen injection vector, 11-13 A) and one DRV fault on 2026-10-30.
import serial, time, re, sys, os, glob, numpy as np
out,secs=sys.argv[1],float(sys.argv[2]); cmds=sys.argv[3:]
PORT=os.environ.get('PORT') or sorted(glob.glob('/dev/cu.usbmodem*'))[0]
sp=serial.Serial(PORT,115200,timeout=0.02); sp.read(65536)
def cmd(c,wt=0.3):
    sp.write((c+'\n').encode()); t=time.time(); b=b''
    while time.time()-t<wt: b+=sp.read(8192)
    return b.decode(errors='replace')
cmd('sq 1',0.2)
for c in cmds:
    wt=0.3
    if '@' in c: c,wt=c.rsplit('@',1); wt=float(wt)
    r=[l for l in cmd(c,wt).splitlines() if l.startswith(('#','!'))]; print('>',c,'|',(r or [''])[-1][:120],flush=True)
ENC_ONLY=os.environ.get('POLL','')=='enc'
rows=[]; t0=time.time(); buf=''
while time.time()-t0<secs:
    sp.write(b'enc\n' if ENC_ONLY else b'hrt\nenc\n'); t=time.time()
    while time.time()-t<0.3:
        buf+=sp.read(4096).decode(errors='replace')
        m1=re.search(r'#hrt vh=[^\n]*?meas=(-?[\d.]+) hat=(-?[\d.]+)',buf); m2=re.search(r'#enc [^\n]*?acc=(-?[\d.]+)deg[^\n]*?elec=(-?[\d.]+)deg[^\n]*?hall sec=(\d+)[^\n]*\n',buf)
        if m2 and (m1 or ENC_ONLY):
            rows.append((t-t0,float(m2.group(2)),int(m2.group(3)),float(m1.group(2)) if m1 else np.nan,float(m1.group(1)) if m1 else np.nan,float(m2.group(1)))); buf=buf[m2.end():]; break
print('> stop |',cmd('stop',0.8).strip().splitlines()[-1:]); a=np.array(rows); np.savez(out,a=a)
print(f'{len(a)} rows in {secs:.0f} s ({len(a)/secs:.0f} Hz), acc {a[0,5]:.1f} -> {a[-1,5]:.1f} deg mech, sectors seen {sorted(set(a[:,2].astype(int)))}')
