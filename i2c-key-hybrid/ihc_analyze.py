#!/usr/bin/env python3
"""Decode i2c-key-hybrid captures (raw (SCL,SDA) state bytes, 1 byte per PCINT
event, ASCII replies bracketed by 0x00 sentinels) and compare I2C payloads per
phase: idle vs fake press vs physical press.

A state byte is 0x00..0x03; anything >= 0x20 is reply ASCII (skipped).
Decoder = i2c_decode.py state machine, reset per ASCII-free zone so reply
gaps cannot corrupt a transaction.

Usage: /usr/bin/python3 ihc_analyze.py [idle.bin fake.bin phys.bin]
"""
import sys, collections

def reset(prev):
    return (1, 1, False, [], 'S', 0, 0)  # scl, sda, in_txn, run, marker, cur, bits

def feed(st, prev):
    scl, sda = st & 1, (st >> 1) & 1
    pscl, psda = prev[0], prev[1]
    prev = (scl, sda, prev[2], prev[3], prev[4], prev[5], prev[6])
    txns = []
    if pscl == scl:
        if scl and psda and not sda:            # START / repeated START
            if prev[2] and prev[3]:             # repeated: close old run
                txns.append((prev[4], close(prev[3])))
            prev = (scl, sda, True, [], 'r' if prev[2] else 'S', 0, 0)
        elif scl and not psda and sda:          # STOP
            if prev[2]:
                txns.append((prev[4], close(prev[3])))
                prev = (scl, sda, False, [], 'S', 0, 0)
        return txns, prev
    if not pscl and scl and prev[2]:            # SCL rising: sample SDA
        if prev[6] < 8:
            prev = (scl, sda, prev[2], prev[3], prev[4], (prev[5] << 1) | sda, prev[6] + 1)
        else:
            run = prev[3] + [[prev[5], sda]]
            prev = (scl, sda, prev[2], run, prev[4], 0, 0)
    return txns, prev

def close(run):
    return run

def analyze(path):
    data = open(path, 'rb').read()
    prev = reset(None)
    txns = []  # (bytes-tuple)
    n_state = n_ascii = 0
    for b in data:
        if b >= 0x20:
            n_ascii += 1
            prev = reset(None)          # reply zone: reset to avoid junk
            continue
        n_state += 1
        ts, prev = feed(b, prev)
        for marker, run in ts:
            if run:
                txns.append(bytes(x[0] for x in run))
    return n_state, n_ascii, txns

def payload_hist(txns):
    h = collections.Counter()
    for t in txns:
        h[t] += 1
    return h

def main():
    files = sys.argv[1:] or [
        '/tmp/ovenbuild-v22/ihc_idle.bin',
        '/tmp/ovenbuild-v22/ihc_fake.bin',
        '/tmp/ovenbuild-v22/ihc_phys.bin',
    ]
    allhist = {}
    for path in files:
        name = path.split('/')[-1]
        n_state, n_ascii, txns = analyze(path)
        hist = payload_hist(txns)
        allhist[name] = hist
        print(f'== {name}: {len(data if False else txns)} txns, {n_state} state bytes, {n_ascii} ascii bytes')
        for t, n in hist.most_common(12):
            print(f'  {t.hex(" "):32s} x{n}')
        print()
    # diff: what appears in phys but not idle/fake, and in fake but not phys
    if len(files) >= 3:
        idle, fake, phys = allhist.values()
        pset, iset, fset = set(phys), set(idle), set(fake)
        print('== phys-only payloads (physical press signature):')
        for t in sorted(pset - iset - fset, key=lambda t: -phys[t]):
            print(f'  {t.hex(" "):32s} x{phys[t]}')
        print('== fake-only payloads (does the matrix MCU report our fake press?):')
        for t in sorted(fset - iset - pset, key=lambda t: -fake[t]):
            print(f'  {t.hex(" "):32s} x{fake[t]}')
        print('== phys payloads also seen in fake:')
        for t in sorted(pset & fset, key=lambda t: -phys[t]):
            print(f'  {t.hex(" "):32s} phys x{phys[t]}  fake x{fake[t]}')

if __name__ == '__main__':
    main()
