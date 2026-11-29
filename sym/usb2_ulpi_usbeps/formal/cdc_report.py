#!/usr/bin/env python3
"""Structural clock domain crossing report for usb2_ulpi_usbeps.

Reads the flattened netlist (yosys write_json of dut_init.il) and lists every
state element (flip-flop, RAM write port, BRAM port) whose data / enable /
reset inputs depend combinationally on state or inputs of the other clock
domain. Each crossing must be one of the known safe structures:

  sync       first stage of a synchronizer (lib/cc/synchronizer.v)
  gray       gray counter bits into cc_counter synchronizers
  ram_async  asynchronous read of the axis_cc_fifo RAM (written in the other
             domain, read once the synchronized pointer covers the entry)
  bram       the dual clock BRAM (blk_mem_gen_usb), protocol ordered by the
             updfifo / cnffifo messages

usage: cdc_report.py design.json
"""
import json
import sys
from collections import defaultdict

PHY, SYS, CONST = "phy_clk", "clk", "const"

PORT_DOMAIN = {
    "phy_rst": PHY, "phy_di": PHY, "phy_dir": PHY, "phy_nxt": PHY,
    "cfg_usb2_en": CONST,
    "rst": SYS,
    "sn_axis_endpoint_rx_valid": SYS, "sn_axis_endpoint_rx_last": SYS,
    "sn_axis_endpoint_rx_data": SYS, "sn_axis_endpoint_rx_keep": SYS,
    "sn_axis_endpoint_rx_stall": SYS,
    "mn_axis_endpoint_tx_busy": SYS, "mn_axis_endpoint_tx_ready": SYS,
}

FF_TYPES = {"$dff", "$dffe", "$sdff", "$sdffe", "$sdffce", "$adff", "$adffe",
            "$aldff", "$aldffe", "$dffsr", "$dffsre"}


def main():
    d = json.load(open(sys.argv[1]))
    m = d["modules"]["usb2_ulpi_usbeps"]
    names = {}
    for n, w in m["netnames"].items():
        for b in w["bits"]:
            if isinstance(b, int) and (b not in names or n[0] != "$"):
                names[b] = n
    clk_bits = {m["ports"]["phy_clk"]["bits"][0]: PHY, m["ports"]["clk"]["bits"][0]: SYS}

    # bit -> (driver kind, info)
    drv = {}
    for p, pd in m["ports"].items():
        if pd["direction"] == "input":
            for b in pd["bits"]:
                drv[b] = ("port", p)
    comb_inputs = {}     # cell -> list of input bits
    state = {}           # cell -> (domain, kind)
    for cn, c in m["cells"].items():
        t = c["type"]
        dirs = c.get("port_directions", {})
        conns = c["connections"]
        if t in FF_TYPES:
            dom = clk_bits.get(conns["CLK"][0], "?")
            state[cn] = (dom, "ff")
            for b in conns["Q"]:
                drv[b] = ("state", cn)
        elif t == "$mem_v2" and int(str(c["parameters"]["WR_PORTS"]), 2) == 0:
            # ROM: constant contents
            for b in conns["RD_DATA"]:
                drv[b] = ("port", "cfg_usb2_en")
        elif t == "$mem_v2":
            wclk = [b for b in conns["WR_CLK"]]
            wdom = {clk_bits.get(b, "?") for b in wclk} or {"?"}
            dom = wdom.pop() if len(wdom) == 1 else "?"
            state[cn] = (dom, "mem")
            for b in conns["RD_DATA"]:
                drv[b] = ("state", cn)
        elif t == "blk_mem_gen_usb" or t.startswith("\\blk_mem_gen_usb") or "blk_mem_gen_usb" in t:
            state[cn + ".A"] = (PHY, "bram")
            state[cn + ".B"] = (SYS, "bram")
            for b in conns["douta"]:
                drv[b] = ("state", cn + ".A")
            for b in conns["doutb"]:
                drv[b] = ("state", cn + ".B")
        else:
            ins = []
            for p, bits in conns.items():
                if dirs.get(p) == "output":
                    for b in bits:
                        drv[b] = ("comb", cn)
                else:
                    ins += bits
            comb_inputs[cn] = ins

    memo = {}

    def sources(bit, stack=()):
        """set of (domain, state cell or port) feeding this bit combinationally"""
        if not isinstance(bit, int):
            return frozenset()
        if bit in memo:
            return memo[bit]
        k = drv.get(bit)
        if k is None:
            r = frozenset()
        elif k[0] == "port":
            r = frozenset({(PORT_DOMAIN.get(k[1], "?"), "port:" + k[1])})
        elif k[0] == "state":
            r = frozenset({(state[k[1]][0], k[1])})
        else:
            memo[bit] = frozenset()      # break loops
            acc = set()
            for b in comb_inputs[k[1]]:
                acc |= sources(b)
            r = frozenset(acc)
        memo[bit] = r
        return r

    sys.setrecursionlimit(100000)
    crossings = defaultdict(set)   # (dest cell, dest dom) -> set(src)
    for cn, c in m["cells"].items():
        t = c["type"]
        conns = c["connections"]
        if t in FF_TYPES:
            dom = state[cn][0]
            ins = [b for p, bits in conns.items() if p not in ("CLK", "Q") for b in bits]
            dests = [(cn, dom, ins)]
        elif t == "$mem_v2" and cn in state:
            dom = state[cn][0]
            ins = [b for p in ("WR_EN", "WR_ADDR", "WR_DATA") for b in conns[p]]
            dests = [(cn, dom, ins)]
            # async read address: the read data belongs to the reader
            rins = conns["RD_ADDR"]
            rdom = {s[0] for b in rins for s in sources(b)} - {CONST}
            if rdom and rdom != {dom}:
                crossings[(cn + " (async read)", "/".join(sorted(rdom)))].add((dom, cn + " contents"))
        elif "blk_mem_gen_usb" in t:
            a = [b for p in ("ena", "wea", "addra", "dina") for b in conns[p]]
            bb = [b for p in ("enb", "web", "addrb", "dinb") for b in conns[p]]
            dests = [(cn + ".A", PHY, a), (cn + ".B", SYS, bb)]
        else:
            continue
        for (dn, dom, ins) in dests:
            for b in ins:
                for (sd, sc) in sources(b):
                    if sd not in (dom, CONST):
                        crossings[(dn, dom)].add((sd, sc))

    def pretty(cn):
        c = m["cells"].get(cn)
        if c:
            q = c["connections"].get("Q") or c["connections"].get("RD_DATA") or []
            if q and isinstance(q[0], int) and q[0] in names:
                return names[q[0]]
            return c.get("attributes", {}).get("src", cn)
        return cn

    print(f"{len(state)} state elements, {len(crossings)} with a cross-domain input:")
    for (dn, dom), srcs in sorted(crossings.items(), key=lambda x: pretty(x[0][0])):
        src_l = sorted({pretty(s[1]) if not s[1].startswith("port:") else s[1] for s in srcs})
        print(f"  [{dom}] {pretty(dn)}")
        for s in src_l:
            print(f"        <- {s}")


if __name__ == "__main__":
    main()
