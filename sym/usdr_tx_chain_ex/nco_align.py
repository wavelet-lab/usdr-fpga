#!/usr/bin/env python3
"""fir_old.txt / fir_new.txt of tb_usdr_tx_chain_ex.

  nco_align.py <dir>          -> "dly_old dly_new": source delays (i_clk cycles) that give
                                 the same steady-state FIR output sample the same NCO tick
  nco_align.py <dir> check    -> compare the FIR output streams and the NCO ticks

Each line: <NCO0 value> <FIR output word>. NCO0 is odd, so the tick count is
value * NCO0^-1 mod 2^32. Delaying a source by d i_clk cycles delays its FIR outputs by d.
"""
import sys
NCO0 = 0x0B851EB9
INV = pow(NCO0, -1, 1 << 32)


def load(path):
    out = []
    for ln in open(path):
        v, w = ln.split()
        out.append(((int(v, 16) * INV) & 0xffffffff, w))
    return out


d = sys.argv[1]
o = load(f"{d}/fir_old.txt")
n = load(f"{d}/fir_new.txt")
ow = [w for _, w in o]
nw = [w for _, w in n]
# FIR word offset: new[j] == old[j + s] over the second half
best = None
for s in range(-64, 65):
    js = [j for j in range(len(n) // 2, len(n)) if 0 <= j + s < len(o)]
    if len(js) > 100 and all(nw[j] == ow[j + s] for j in js):
        best = s
        break
if best is None:
    sys.exit(f"nco_align: FIR outputs differ ({d})")
j = len(n) * 3 // 4
dt = o[j + best][0] - n[j][0]          # old tick - new tick for the same sample
if len(sys.argv) > 2:
    first = next(k for k in range(len(n)) if all(nw[m] == ow[m + best] for m in range(k, len(n)) if 0 <= m + best < len(o)))
    gaps_o = [o[k + 1][0] - o[k][0] for k in range(len(o) // 2, len(o) - 1)]
    print(f"FIR outputs equal from new word {first} of {len(n)} (offset {best}); "
          f"NCO tick difference for the same sample: {dt}; old steady-state ticks/sample: "
          f"{min(gaps_o)}..{max(gaps_o)}")
    sys.exit(0 if dt == 0 else 1)
print(f"{max(-dt, 0)} {max(dt, 0)}")
