#!/usr/bin/env python3
"""Three-phase I2C capture on the i2c-key-hybrid board (1 Mbaud, /dev/ttyACM0):
  A) 20 s idle          -> ihc_idle.bin
  B) 20 s fake press    -> ihc_fake.bin   (v2.2e pre-pull on 1/1, refresh every 2.5 s)
  C) 23 s physical      -> ihc_phys.bin   (PRESS A a few times when prompted)
Usage: /usr/bin/python3 ihc_run.py
"""
import serial, time, sys

PORT = '/dev/ttyACM0'
BAUD = 1000000
OUTDIR = sys.argv[1] if len(sys.argv) > 1 else '/tmp/ovenbuild-v22'

def drain(s, f, seconds):
    t0 = time.time()
    n = 0
    while time.time() - t0 < seconds:
        b = s.read(4096)
        if b:
            f.write(b)
            n += len(b)
    f.flush()
    return n

s = serial.Serial(PORT, BAUD, timeout=0.2)
s.dtr = True
time.sleep(1.0)
s.dtr = False
time.sleep(1.2)

# wait for BOOT marker
buf = b''
t0 = time.time()
while time.time() - t0 < 8:
    buf += s.read(1024)
    if b'BOOT i2c-key-hybrid' in buf:
        print('BOOT seen, board live')
        break
else:
    print('NO BOOT MARKER, giving up'); sys.exit(1)

fa = open(f'{OUTDIR}/ihc_idle.bin', 'wb')
print('=== PHASE A: 20 s idle ===')
print(f'idle bytes: {drain(s, fa, 20)}')
fa.close()

fb = open(f'{OUTDIR}/ihc_fake.bin', 'wb')
print('=== PHASE B: 20 s fake press 1/1 (v2.2e pre-pull) ===')
s.write(b'1 1\n')
t0 = time.time()
while time.time() - t0 < 20:
    b = s.read(4096)
    if b:
        fb.write(b)
    if time.time() - t0 > 2.5:   # refresh hold (MAX_HOLD 3 s)
        s.write(b'1 1\n')
        t0 = time.time()
s.write(b'0 0\n')
time.sleep(0.3)
fb.close()
print('fake bytes: ', end=''); print(fb.flush() or 0 or open(f'{OUTDIR}/ihc_fake.bin','rb').read().__len__())

fp = open(f'{OUTDIR}/ihc_phys.bin', 'wb')
print('=== PHASE C: PRESS BUTTON A a few times in the next 23 s ===')
time.sleep(2)
n = drain(s, fp, 23)
fp.close()
print(f'phys bytes: {n}')

s.dtr = True
time.sleep(0.5)
s.close()
print('done:', OUTDIR)
