#!/usr/bin/env python3
# 'press 1 1' with log ON (diagnostic), current oven mode.
import time, serial
s = serial.Serial('/dev/ttyACM0', 115200, timeout=0.1)
s.dtr = True
buf=b''; t0=time.time(); booted=False
while time.time()-t0 < 6.0:
    buf += s.read_all()
    if b'BOOT' in buf: booted=True; break
assert booted, "no BOOT"
s.write(b'L1\n'); time.sleep(0.15)
s.write(b'1 1\n'); time.sleep(0.15)
t_arm=time.time()
while time.time()-t_arm < 2.0:
    buf += s.read_all()
s.write(b'0 0\n'); time.sleep(0.15)
time.sleep(0.3)
s.close()
open('/tmp/ovenbuild-v21/sim11_v22b.bin','wb').write(buf)
print("bytes:", len(buf))
