#!/usr/bin/env python3
"""Helpers for run_sim.sh.

align <align.txt>        print dly_new (clocks) so that both DUTs start on the same pair
cmp <old> <new> <tag>    compare output word streams, allowing a constant start offset
"""
import sys


def align(path):
    seq = {'old': [], 'new': []}
    for ln in open(path):
        who, _, i, q = ln.split()
        seq[who].append((i, q))
    o, n = seq['old'], seq['new']
    best = None
    for s in range(-12, 13):
        # pairs: new[j] == old[j + s]
        pairs = [(o[j + s], n[j]) for j in range(len(n)) if 0 <= j + s < len(o)]
        pairs = pairs[4:]  # old ISERDES delivers reset junk first
        if len(pairs) >= 8 and all(a == b for a, b in pairs):
            best = s
            break
    if best is None:
        sys.exit("align: no match between old and new input sequences")
    print(2 * best)


def cmp(fo, fn, tag):
    o = [l.strip() for l in open(fo) if l.strip()]
    n = [l.strip() for l in open(fn) if l.strip()]
    best = None
    for s in range(-200, 201):
        idx = [j for j in range(len(n)) if 0 <= j + s < len(o)]
        tail = idx[len(idx) // 4:]          # skip FIR startup
        bad = sum(1 for j in tail if n[j] != o[j + s])
        if best is None or bad < best[1]:
            best = (s, bad, len(tail), idx)
    s, bad, nt, idx = best
    # first exact match index from the start, to report startup length
    first_eq = next((j for j in idx if all(n[k] == o[k + s] for k in idx if k >= j)), None)
    status = "PASS" if bad == 0 else "FAIL"
    print(f"  [{tag}] {status}: offset {s}, {nt - bad}/{nt} steady-state words equal, "
          f"identical from new word {first_eq} of {len(n)} (old {len(o)} words)")
    nz = sum(1 for w in n if 'x' not in w and int(w, 16) != 0)
    nx = sum(1 for j in tail if 'x' in n[j])
    print(f"  [{tag}] non-zero new words: {nz}, X words in compared range: {nx}")
    return bad == 0 and nx == 0


if __name__ == '__main__':
    if sys.argv[1] == 'align':
        align(sys.argv[2])
    else:
        sys.exit(0 if cmp(sys.argv[2], sys.argv[3], sys.argv[4]) else 1)
