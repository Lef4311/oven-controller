#!/usr/bin/env python3
# hold_h1.py -- solid D8 (column 1) hold: electrically a physical button A
# press, but held continuously with no row choreography.
# Watch the oven display during the 2.5 s hold.
import serial, time

PORT = '/dev/ttyACM0'
HOLD = 2.5

s = serial.Serial(PORT, 115200, timeout=0.5)
s.dtr = True
time.sleep(1.0)
s.reset_input_buffer()

s.write(b'H1\n')
time.sleep(0.3)
print("arm    :", s.read(s.in_waiting))

t1 = time.time()
while time.time() - t1 < HOLD:          # <- watch the oven here
    pass

s.write(b'H0\n')
time.sleep(0.3)
print("release:", s.read(s.in_waiting))
s.close()
