#!/usr/bin/env python3
"""Decode the raw I2C edge stream from i2c-capture.ino.

i2c-capture streams one byte per PCINT event:
    bit 0 (byte & 0x01)      = SCL (A0)
    bit 1 ((byte >> 1) & 1)  = SDA (A1)

Rules:
    START: SCL stays 1, SDA transitions 1 -> 0
    STOP:  SCL stays 1, SDA transitions 0 -> 1
    SCL 0 -> 1: sample SDA; 8 bits MSB-first = a byte, the 9th
                rising sample = that byte's ACK (0='a') / NACK (1='n')

Output: one line per transaction: a marker (S = full START,
r = repeated START), then each byte in hex followed by 'a'/'n' for its
ACK bit, then ' P' when the transaction ended with a STOP.

Usage:
    i2c_decode.py FILE [--summary]   replay a captured raw byte file
    i2c_decode.py                    live: /dev/ttyACM0 @ 1,000,000
--summary prints per-address ACK vs NACK transaction counts.
"""
import sys

prev_scl, prev_sda = 1, 1   # idle: both high
in_txn = False
run = []                    # list of [byte, ack-or-None] for current transaction
run_marker = 'S'
cur = 0
bits = 0
txns = []                   # (marker, [addr, ack]) per closed transaction


def close_run(stop):
    global in_txn, run
    if run:
        parts = []
        for b, ack in run:
            s = '%02X' % b
            if ack is not None:
                s += 'a' if ack == 0 else 'n'
            parts.append(s)
        print(run_marker + ' ' + ' '.join(parts) + (' P' if stop else ''))
        txns.append((run_marker, run[0]))
        run = []
    in_txn = False


def feed(b):
    global prev_scl, prev_sda, in_txn, run, cur, bits, run_marker

    scl, sda = b & 0x01, (b >> 1) & 0x01
    pscl, psda = prev_scl, prev_sda
    prev_scl, prev_sda = scl, sda

    if pscl == scl:
        # SDA-only transition
        if scl and psda and not sda:          # START / repeated START
            repeated = in_txn and bool(run)
            if repeated:
                close_run(False)
            in_txn = True
            run_marker = 'r' if repeated else 'S'
            run, cur, bits = [], 0, 0
        elif scl and not psda and sda:        # STOP
            close_run(True)
        return

    if not pscl and scl and in_txn:           # SCL rising edge: sample SDA
        if bits < 8:
            cur = (cur << 1) | sda
            bits += 1
        else:                                 # 9th sample = ACK/NACK of `cur`
            run.append([cur, sda])
            cur, bits = 0, 0


def summary():
    ack = {}
    nack = {}
    for marker, (addr, a) in txns:
        if a is None:
            continue
        d = ack if a == 0 else nack
        d[addr] = d.get(addr, 0) + 1
    print('\n--- summary: address : ACKed txns : NACKed txns ---')
    for a in sorted(set(ack) | set(nack)):
        print('  0x%02X : %d : %d' % (a, ack.get(a, 0), nack.get(a, 0)))


def main():
    args = [a for a in sys.argv[1:] if a != '--summary']
    if args:
        for b in open(args[0], 'rb').read():
            feed(b)
        if '--summary' in sys.argv[1:]:
            summary()
    else:
        import serial
        ser = serial.Serial('/dev/ttyACM0', 1000000, timeout=0.2)
        print('live from /dev/ttyACM0 @ 1000000', file=sys.stderr)
        while True:
            for b in ser.read(256):
                feed(b)


if __name__ == '__main__':
    main()
