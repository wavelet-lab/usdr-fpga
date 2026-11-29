#!/usr/bin/env python3
"""Compare the yosys replay of usb2_ulpi_usbeps with the iverilog run.

gen_init.sh replays the DUT inputs from the iverilog FST in yosys (sim -r)
and keeps the final state. The replay is valid only if yosys computes the
same DUT behaviour: compare the DUT outputs (and a few internal registers)
of both runs at every phy_clk rising edge from FROM_PS on. x / z in the
iverilog dump (power-on, unreset state) match anything.

usage: compare_replay.py ref.vcd ref_scope replay.vcd replay_scope from_ps to_ps
"""
import sys

SIGNALS = [
    "phy_do", "phy_doe", "phy_stp", "usb_bus_reset", "usb2_stat",
    "sn_axis_endpoint_rx_ready", "mn_axis_endpoint_tx_valid",
    "m_axis_endpoint_tx_last", "m_axis_endpoint_tx_keep", "m_axis_endpoint_tx_data",
    "self_usb_addr", "usb_configured", "cfg_usb_highspeed",
]
CLOCK = "phy_clk"


def parse(path, scope, names):
    """-> {name: [(time, value_str)]} for scope.name; values as bit strings."""
    want = set(names) | {CLOCK}
    ids = {}          # id -> name
    path_stack = []
    tl = {n: [] for n in want}
    t = 0
    with open(path, "r", errors="replace") as f:
        in_defs = True
        for line in f:
            if in_defs:
                tok = line.split()
                if not tok:
                    continue
                if tok[0] == "$scope":
                    path_stack.append(tok[2])
                elif tok[0] == "$upscope":
                    path_stack.pop()
                elif tok[0] == "$var":
                    # $var wire 8 ! name [msb:lsb] $end
                    name = tok[4]
                    if ".".join(path_stack) == scope and name in want:
                        ids.setdefault(tok[3], []).append(name)
                elif tok[0] == "$enddefinitions":
                    in_defs = False
                continue
            c = line[0] if line else ""
            if c == "#":
                t = int(line[1:])
            elif c in "01xzXZ":
                i = line[1:].strip()
                for n in ids.get(i, ()):
                    tl[n].append((t, c.lower()))
            elif c in "bB":
                v, i = line[1:].split()
                for n in ids.get(i, ()):
                    tl[n].append((t, v.lower()))
    missing = [n for n in want if not tl[n]]
    return tl, missing


def value_at(series, t, idx):
    # last change at or before t (series sorted); idx is a cursor list
    i = idx[0]
    while i + 1 < len(series) and series[i + 1][0] <= t:
        i += 1
    idx[0] = i
    return series[i][1] if series and series[i][0] <= t else "x"


def norm(v, w):
    v = v.lstrip("b")
    if len(v) < w:
        v = (v[0] if v[0] in "xz" else "0") * (w - len(v)) + v
    return v


def main():
    ref, rscope, rep, pscope, t0, t1 = sys.argv[1:7]
    t0, t1 = int(t0), int(t1)
    a, ma = parse(ref, rscope, SIGNALS)
    b, mb = parse(rep, pscope, SIGNALS)
    if ma or mb:
        print("missing signals: ref", ma, "replay", mb)
    names = [n for n in SIGNALS if a.get(n) and b.get(n)]
    # rising edges of phy_clk in the reference
    edges = []
    prev = "0"
    for (t, v) in a[CLOCK]:
        if prev == "0" and v == "1" and t0 <= t <= t1:
            edges.append(t)
        prev = v
    bad = 0
    cur_a = {n: [0] for n in names}
    cur_b = {n: [0] for n in names}
    for t in edges:
        ts = t - 1          # value just before the edge
        for n in names:
            va = value_at(a[n], ts, cur_a[n])
            vb = value_at(b[n], ts, cur_b[n])
            w = max(len(va.lstrip("b")), len(vb.lstrip("b")))
            va, vb = norm(va, w), norm(vb, w)
            if any(x not in "xz" and x != y for x, y in zip(va, vb)):
                bad += 1
                if bad <= 10:
                    print(f"MISMATCH t={ts} {n}: iverilog {va} yosys {vb}")
    print(f"compared {len(names)} signals at {len(edges)} phy_clk edges: "
          f"{bad} mismatches")
    sys.exit(1 if bad or not edges else 0)


if __name__ == "__main__":
    main()
