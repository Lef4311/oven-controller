#!/usr/bin/env python3
"""Identify SDA vs SCL from an oven-controller recording.

    python3 analyze_i2c.py [FILE]

FILE  raw stream capture (default: oven.log), one 12-column line per
      edge event: <t> D2..D6 D8..D11 A0 A1   (A* here 0/1 = I2C level)

Splitting the data into epochs at t-restarts (board resets), it
reports per epoch and per line:
  - edge count, mean/median spacing, periodicity (std/mean)
  - "toggled while the other line was high" ratio: SDA moves only
    while SCL is low, so the lower ratio is the SDA candidate;
    the classic START (SDA falling while SCL high) is counted too
  - a verdict, an estimated clock rate, and the first bytes decoded
    (bit = SDA level sampled at each SCL rising edge after a START)
"""
import sys, statistics as st
from collections import Counter

A0, A1 = 10, 11     # field indexes
NAMES = ["D2", "D3", "D4", "D5", "D6", "D8", "D9", "D10", "D11", "A0", "A1"]

def parse(path):
    rows = []
    for line in open(path, "rb").read().decode("latin-1").splitlines():
        p = line.split()
        if len(p) == 12 and all(x.isdigit() for x in p):
            rows.append([int(x) for x in p])
    return rows

def epochs(rows):
    out, cur = [], []
    for r in rows:
        if cur and r[0] < cur[-1][0]:
            out.append(cur); cur = []
        cur.append(r)
    if cur:
        out.append(cur)
    return out

def analyze_epoch(e, label):
    print("== epoch %s: %d lines, t %d..%d (%.1f s) =="
          % (label, len(e), e[0][0], e[-1][0], (e[-1][0] - e[0][0]) / 1e6))
    # dedupe consecutive identical states
    seq = []
    for r in e:
        if not seq or seq[-1][1:] != r[1:]:
            seq.append(r)
    for li, name in ((A0, "A0"), (A1, "A1")):
        other = A1 if li == A0 else A0
        edges, viol, both = [], 0, 0
        for i in range(1, len(seq)):
            t = seq[i][0]
            d_self = seq[i][li] != seq[i - 1][li]
            d_other = seq[i][other] != seq[i - 1][other]
            if d_self:
                edges.append((t, seq[i - 1][li], seq[i][li]))
                if d_other:
                    both += 1
                elif seq[i][other] == 1:   # moved while other is high
                    viol += 1
        if not edges:
            print("  %s: no edges" % name)
            continue
        gaps = [b[0] - a[0] for a, b in zip(edges, edges[1:])]
        mean = st.mean(gaps) if gaps else 0
        cv = (st.pstdev(gaps) / mean) if mean else 0
        falls_while_other_hi = sum(1 for (t, f, v) in edges
                                   if v == 0 and f == 1 and seq_edges_other_hi(seq, edges, (t, f, v), li))
        print("  %s: %d edges (%.1f/s), edge gap median %d us mean %d us cv %.2f, "
              "both-changed %d, toggled-while-other-high %d (%.0f%%), starts %d"
              % (name, len(edges), len(edges) / ((e[-1][0] - e[0][0]) / 1e6 or 1),
                 st.median(gaps) if gaps else 0, int(mean), cv,
                 both, viol, 100.0 * viol / len(edges),
                 falls_while_other_hi))
    verdict(seq, e)

def seq_edges_other_hi(seq, edges, edge, li):
    # SDA falling edge counted as START when the other line is high at
    # that moment AND the other line did not change in the same line
    (t, f, v) = edge
    i = next(i for i, r in enumerate(seq) if r[0] == t and r[li] == v and i > 0)
    other = A1 if li == A0 else A0
    return seq[i][other] == 1 and seq[i][other] == seq[i - 1][other]

def verdict(seq, e):
    # SDA = the line that (almost) never toggles while the other is high
    c = Counter()
    for li, name in ((A0, "A0"), (A1, "A1")):
        other = A1 if li == A0 else A0
        for i in range(1, len(seq)):
            if seq[i][li] != seq[i - 1][li] and seq[i][other] == seq[i - 1][other] == 1:
                c[name] += 1
    if not c and sum(1 for i in range(1, len(seq))
                     if seq[i][A0] != seq[i - 1][A0] or seq[i][A1] != seq[i - 1][A1]) == 0:
        print("  verdict: both lines idle (no I2C traffic captured)")
        return
    sda = min(c, key=c.get) if c else None
    if sda:
        print("  verdict: %s looks like SDA (toggled while other high: %d vs %d)"
              % (sda, c[sda], c[A1 if sda == "A0" else "A0"]))
    # clock estimate from SCL edges
    if sda:
        scl = "A1" if sda == "A0" else "A0"
        li, oi = A1 if sda == "A0" else A0, A0 if sda == "A0" else A1
        t_prev = None
        half = []
        for i in range(1, len(seq)):
            if seq[i][li] != seq[i - 1][li]:
                if t_prev is not None:
                    half.append(seq[i][0] - t_prev)
                t_prev = seq[i][0]
        if half:
            print("  clock estimate: ~%.0f kHz (median SCL half-period %d us)"
                  % (1e6 / (2 * st.median(half)), st.median(half)))
    # decode first bytes: START = SDA falling while SCL high,
    # bit = SDA sampled at each SCL rising edge, STOP = SDA rising
    # while SCL high
    if sda:
        li = A0 if sda == "A0" else A1
        oi = A1 if li == A0 else A0
        started, bitcount, acc = False, 0, 0
        out = []
        for i in range(1, len(seq)):
            dl = seq[i][li] != seq[i - 1][li]
            do_ = seq[i][oi] != seq[i - 1][oi]
            if not started:
                if dl and not do_ and seq[i - 1][li] == 1 and seq[i][li] == 0 \
                   and seq[i][oi] == 1:
                    started, bitcount, acc = True, 0, 0
            else:
                if do_ and seq[i][oi] == 1:                    # SCL rising
                    acc = (acc << 1) | seq[i][li]
                    bitcount += 1
                    if bitcount == 8:
                        out.append(((acc >> 1) & 0x7F, acc & 1))
                        bitcount, acc = 0, 0
                elif not do_ and dl and seq[i - 1][li] == 0 and seq[i][li] == 1 \
                     and seq[i][oi] == 1:                      # STOP
                    break
        if out:
            print("  first bytes: " + " ".join(
                "0x%02X %s" % ((a << 1) | rw, "R" if rw else "W")
                for a, rw in out[:8]))
        elif started:
            print("  START seen but no complete 8-bit byte before epoch end")
        else:
            print("  no START condition seen")

def main():
    path = sys.argv[1] if len(sys.argv) > 1 else "oven.log"
    rows = parse(path)
    if not rows:
        print("no 12-column lines in", path)
        return
    ep = epochs(rows)
    print("%d epochs (t-restarts = board resets)" % len(ep))
    for i, e in enumerate(sorted(ep, key=len, reverse=True)[:3]):
        analyze_epoch(e, "largest-first #%d" % i)

if __name__ == "__main__":
    main()
