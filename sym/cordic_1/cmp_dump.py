#!/usr/bin/env python3
# Compare two tb_cordic_1_dump.v output dumps: "cycle x y hex48" per valid output.
import sys, collections
ref = [l.split() for l in open(sys.argv[1])]
dut = [l.split() for l in open(sys.argv[2])]
name = sys.argv[3] if len(sys.argv) > 3 else sys.argv[2]
if len(ref) != len(dut):
    print(f'{name}: FAIL output count {len(dut)} != {len(ref)}'); sys.exit(1)
timing = sum(a[0] != b[0] for a, b in zip(ref, dut))
words = sum(a[3] != b[3] for a, b in zip(ref, dut))
d = collections.Counter((int(b[1]) - int(a[1]), int(b[2]) - int(a[2])) for a, b in zip(ref, dut))
maxd = max(max(abs(k[0]), abs(k[1])) for k in d)
print(f'{name}: {len(ref)} outputs, timing mismatches {timing}, word mismatches {words} '
      f'({100.0 * words / len(ref):.2f}%), max |diff| {maxd} LSB')
sys.exit(0 if timing == 0 and maxd <= 1 else 1)
