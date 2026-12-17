#!/usr/bin/env python3
"""25 s physical-press I2C capture (no arming: board is passive during this).
Run: /usr/bin/python3 -u ihc_phys.py
PRESS BUTTON A a few times when the prompt appears (1-2 s each, as normal).
"""
import serial, time

s = serial.Serial('/dev/ttyACM0', 1000000, timeout=0.2)
s.dtr = True
time.sleep(1.0)
s.dtr = False
print('board reset, 3 s settle...', flush=True)
time.sleep(3.0)

f = open('/tmp/ovenbuild-v22/ihc_phys.bin', 'wb')
print('NOW PRESS A — 5-8 presses, hold each ~1.5 s. Capturing 25 s...', flush=True)
t0 = time.time()
n = 0
while time.time() - t0 < 25:
    b = s.read(4096)
    if b:
        f.write(b)
        n += len(b)
f.close()
print(f'captured {n} bytes in 25 s', flush=True)
s.close()
