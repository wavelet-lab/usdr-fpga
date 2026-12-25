#!/usr/bin/env python3
"""PCIe link diagnostics over JTAG for 7-series FPGAs (read-only).

Reads the trace memories of the 7-series Integrated Block for PCI Express
"JTAG Debugger" (pcie_7x IP option ENABLE_JTAG_DBG = TRUE) through its
JTAG-to-AXI master, using the Vivado hardware manager, and decodes them:

  * identification registers (is the debugger there and clocked);
  * PHY reset sequence (pipe reset state machine trace, 32 entries; GTP
    encoding on Artix-7 / Zynq 7z012s/7z015, GTX/GTH encoding elsewhere);
  * receiver detection per lane (TX side: are the host's RX terminations seen);
  * LTSSM transition trace (up to 512 transitions since the core's reset);
  * live negotiated link width and speed.

Board independent: the device with a JTAG-to-AXI core is picked from the
JTAG chain.  The debugger is clocked by the PCIe reference clock by default
(sys_clk through a BUFG), so nothing answers when the host does not drive
REFCLK.  The traces restart when the core is reset (sys_rst_n, usually
PERST#); on boards that tie sys_rst_n high they cover the time since the
FPGA was configured.

Usage:
  pcie_diag.py                       # read and decode everything
  pcie_diag.py --raw --json out.json
  pcie_diag.py --simulate linkup     # offline, see --simulate help
"""

import argparse
import json
import os
import subprocess
import sys
import tempfile
import time
from dataclasses import dataclass, field

HERE = os.path.dirname(os.path.abspath(__file__))
VIVADO = os.environ.get("XILINX_VIVADO", "/tools/Xilinx/2025.1/Vivado")

# Debugger address map (pcie_7x_0_debug_probes.v); AXI address = word index.
ID_BASE = 0x1FFF0       # 8 static registers
LTSSM_BASE = 0x1000     # 512 x {2'b0, cur[5:0], 2'b0, pre[5:0]}
LTSSM_DEPTH = 512
RESET_BASE = 0x2000     # 32 x {3'b0, pre[4:0], 3'b0, cur[4:0]}, circular
RESET_DEPTH = 32
RXDET_BASE = 0x3000     # lane l: 0x3000 + (l << 4) + i, i = 0..3
RXDET_DEPTH = 4
INFO_BASE = 0x4000      # lanes, negotiated width, current speed (live)

# (address offset, name, expected or None)
ID_REGS = [
    (0, "slave type", 0x0901),
    (1, "driver version", None),
    (2, "core type", 0x0009),
    (3, "cg version", None),
    (4, "cg alpha version", None),
    (5, "EDA version", None),
    (6, "test register", 0xABCD),
    (7, "next slave", None),
]

# LTSSM encoding, from the IP's own draw_ltssm.tcl.
LTSSM = {
    0x00: "Detect.Quiet", 0x01: "Detect.Quiet",
    0x02: "Detect.Active", 0x03: "Detect.Active",
    0x04: "Polling.Active", 0x05: "Polling.Configuration",
    0x06: "Polling.Compliance.PreSendEIOS",
    0x07: "Polling.Compliance.PreTimeout",
    0x08: "Polling.Compliance.SendPattern",
    0x09: "Polling.Compliance.PostSendEIOS",
    0x0A: "Polling.Compliance.PostTimeout",
    0x0B: "Polling.Compliance.SendPattern",
    0x0C: "Configuration.Linkwidth.Start0",
    0x0D: "Configuration.Linkwidth.Start1",
    0x0E: "Configuration.Linkwidth.Accept0",
    0x0F: "Configuration.Linkwidth.Accept1",
    0x10: "Configuration.Lanenum.Accept",
    0x11: "Configuration.Complete x1", 0x12: "Configuration.Complete x2",
    0x13: "Configuration.Complete x4", 0x14: "Configuration.Complete x8",
    0x15: "Configuration.Idle",
    0x16: "L0",
    0x17: "L1.Entry0", 0x18: "L1.Entry1", 0x19: "L1.Entry2",
    0x1A: "L1.Idle", 0x1B: "L1.Exit",
    0x1C: "Recovery.RcvrLock", 0x1D: "Recovery.RcvrCfg",
    0x1E: "Recovery.Speed0", 0x1F: "Recovery.Speed1",
    0x20: "Recovery.Idle",
    0x21: "Hot Reset",
    0x22: "Disabled.Entry0", 0x23: "Disabled.Entry1",
    0x24: "Disabled.Entry2", 0x25: "Disabled.Idle",
    0x26: "RP Configuration.Linkwidth.Start0",
    0x27: "RP Configuration.Linkwidth.Start1",
    0x28: "RP Configuration.Linkwidth.Start2",
    0x29: "RP Configuration.Linkwidth.Accept0",
    0x2A: "RP Configuration.Linkwidth.Accept1",
    0x2B: "RP Configuration.Linknum.Wait",
    0x2C: "RP Configuration.Linknum.Accept",
    0x2D: "Timeout to Detect",
    0x2E: "Loopback.Entry0", 0x2F: "Loopback.Entry1",
    0x30: "Loopback.Active0", 0x31: "Loopback.Exit0",
    0x32: "Loopback.Exit1", 0x33: "Loopback.MasterEntry0",
}
L0 = 0x16


def ltssm_group(s):
    if s <= 0x03:
        return "Detect"
    if s <= 0x05:
        return "Polling"
    if s <= 0x0B:
        return "Compliance"
    if s <= 0x15 or 0x26 <= s <= 0x2C:
        return "Configuration"
    if s == L0:
        return "L0"
    if s <= 0x1B:
        return "L1"
    if s <= 0x20:
        return "Recovery"
    if s == 0x21:
        return "Hot Reset"
    if s <= 0x25:
        return "Disabled"
    if s == 0x2D:
        return "Timeout"
    if s <= 0x33:
        return "Loopback"
    return "?"


# How far a state is along the bring-up path, for "furthest state reached".
PROGRESS = {"Detect": 0, "Polling": 1, "Compliance": 1, "Configuration": 2,
            "Recovery": 3, "L0": 4, "L1": 4}


def ltssm_name(s):
    return LTSSM.get(s, f"unknown 0x{s:02X}")


# PHY reset state machine encodings.  GTP: <ip>_gtp_pipe_reset.v; GTX and
# GTH: <ip>_pipe_reset.v (the IP's draw_reset.tcl uses this one, so it
# mislabels GTP states).  Each: names, a complete path, the states that
# precede IDLE when the sequence completed, hints for a stuck state.
_PLL_HINT = ("PLL does not lock: REFCLK missing, wrong frequency (100 MHz "
             "expected) or bad MGTAVCC/MGTAVTT")
GT_RESET = {
    "GTP": {
        "states": {
            0x0: "IDLE", 0x1: "CFG_WAIT", 0x2: "PLLRESET",
            0x3: "DRP_X16_START", 0x4: "DRP_X16_DONE", 0x5: "PLLLOCK",
            0x6: "GTRESET", 0x7: "RXPMARESETDONE_1",
            0x8: "RXPMARESETDONE_2", 0x9: "DRP_X20_START",
            0xA: "DRP_X20_DONE", 0xB: "MMCM_LOCK", 0xC: "RESETDONE",
            0xD: "TXSYNC_START", 0xE: "TXSYNC_DONE",
        },
        "path": [0x1, 0x2, 0x3, 0x4, 0x5, 0x6, 0x7, 0x8, 0x9, 0xA, 0xB,
                 0xC, 0xD, 0xE, 0x0],
        "done_from": (0xE,),
        "hints": {
            0x1: "waiting after reset release (normally a few cycles)",
            0x2: "waiting for the GTP PLL to drop lock and RESETDONE to "
                 "clear",
            0x3: "GTP DRP access did not start (DRP clock)",
            0x4: "GTP DRP access did not finish (DRP clock)",
            0x5: "GTP " + _PLL_HINT,
            0x6: "GT reset in progress",
            0x7: "RX PMA reset done never asserted",
            0x8: "RX PMA reset done never deasserted",
            0x9: "GTP DRP access did not start (DRP clock)",
            0xA: "GTP DRP access did not finish (DRP clock)",
            0xB: "pipe-clock MMCM (from TXOUTCLK) does not lock, or RX CDR "
                 "lock missing (unless bypassed in the IP)",
            0xC: "GTP TX/RX RESETDONE not asserted, or PHYSTATUS stuck high",
            0xD: "TX phase alignment did not start",
            0xE: "TX phase alignment did not finish",
        },
    },
    # GTX skips the DRP_X16/RXPMARESETDONE/DRP_X20 states, GTH runs them.
    "GTX": {
        "states": {
            0x00: "IDLE", 0x01: "CFG_WAIT", 0x02: "CPLLRESET",
            0x03: "DRP_X16_START", 0x04: "DRP_X16_DONE", 0x05: "CPLLLOCK",
            0x06: "DRP", 0x07: "GTRESET", 0x08: "RXPMARESETDONE_1",
            0x09: "RXPMARESETDONE_2", 0x0A: "DRP_X20_START",
            0x0B: "DRP_X20_DONE", 0x0C: "MMCM_LOCK", 0x0D: "RESETDONE",
            0x0E: "CPLL_PD", 0x0F: "TXSYNC_START", 0x10: "TXSYNC_DONE",
        },
        "path": [0x01, 0x02, 0x05, 0x06, 0x07, 0x0C, 0x0D, 0x0E, 0x0F,
                 0x10, 0x00],
        "done_from": (0x10, 0x0E),      # CPLL_PD -> IDLE with the TX buffer
        "hints": {
            0x01: "waiting after reset release (normally a few cycles)",
            0x02: "waiting for the CPLL to drop lock and RESETDONE to clear",
            0x03: "GTH DRP access did not start (DRP clock)",
            0x04: "GTH DRP access did not finish (DRP clock)",
            0x05: "C" + _PLL_HINT,
            0x06: "rate/DRP logic not idle (DRP clock)",
            0x07: "GT reset in progress",
            0x08: "RX PMA reset done never asserted",
            0x09: "RX PMA reset done never deasserted",
            0x0A: "GTH DRP access did not start (DRP clock)",
            0x0B: "GTH DRP access did not finish (DRP clock)",
            0x0C: "pipe-clock MMCM (from TXOUTCLK) does not lock, RX CDR "
                  "not locked (unless bypassed), or QPLL not idle",
            0x0D: "TX/RX RESETDONE not asserted, or PHYSTATUS stuck high",
            0x0E: "CPLL power-down step (transient)",
            0x0F: "TX phase alignment did not start",
            0x10: "TX phase alignment did not finish",
        },
    },
}


# Legal transitions besides "any -> CFG_WAIT" (reset): the path, plus for
# GTX/GTH the GTH-only DRP/RXPMARESETDONE detour and the TX-buffer exit.
def _edges(path):
    return set(zip([0x0] + path[:-1], path))


GT_RESET["GTP"]["edges"] = _edges(GT_RESET["GTP"]["path"])
GT_RESET["GTX"]["edges"] = _edges(GT_RESET["GTX"]["path"]) | _edges(
    [0x01, 0x02, 0x05, 0x06, 0x03, 0x04, 0x07, 0x08, 0x09, 0x0A, 0x0B,
     0x0C]) | {(0x0E, 0x00)}


def gt_family(part):
    """GT type of a 7-series part (xc7a..., xc7z015..., xc7k..., ...)."""
    p = (part or "").lower()
    if p.startswith("xc7a") or p.startswith(("xc7z012s", "xc7z015",
                                             "xa7a", "xq7a")):
        return "GTP"
    if p.startswith(("xc7k", "xc7v", "xc7z", "xa7", "xq7")):
        return "GTX"                    # GTH shares the GTX encoding
    return None

PIPE_RXSTATUS = {
    0: "receiver not present",
    3: "receiver present",
}


class AxiError(Exception):
    pass


class VivadoAxi:
    """Vivado batch process running vivado_axi.tcl."""

    def __init__(self, vivado, url, hw_target, dev_filter, axi, verbose):
        self.verbose = verbose
        self.tmp = tempfile.TemporaryDirectory(prefix="pcie_diag_")
        tcl = os.path.join(HERE, "vivado_axi.tcl")
        self.proc = subprocess.Popen(
            [vivado, "-mode", "batch", "-nolog", "-nojournal", "-notrace",
             "-source", tcl],
            cwd=self.tmp.name, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT, text=True, bufsize=1,
            start_new_session=True)
        self._wait()
        res = self.cmd(f"open_target {{{url}}} {{{hw_target}}} {{{dev_filter}}}")
        self.info = dict(kv.split("=", 1) for kv in res.split())
        axis = [a for a in self.info.get("axis", "").split(",") if a]
        if not axis:
            raise RuntimeError(
                "no JTAG-to-AXI core in any device (chain: "
                f"{self.info.get('chain')}); the loaded design was built "
                "without the PCIe JTAG debugger")
        if axi and axi not in axis:
            raise RuntimeError(f"no hw_axi {axi!r} (have {', '.join(axis)})")
        self.axi = axi or axis[0]
        if len(axis) > 1 and not axi:
            print(f"note: several JTAG-to-AXI cores ({', '.join(axis)}), "
                  f"using {self.axi}; pick one with --axi")

    def log(self, s):
        if self.verbose:
            print(f"  [vivado] {s}", file=sys.stderr)

    def _line(self):
        line = self.proc.stdout.readline()
        if not line:
            raise RuntimeError("vivado exited unexpectedly")
        return line.rstrip("\n")

    def _wait(self):
        while True:
            line = self._line()
            if line.startswith("@@READY"):
                return
            self.log(line)

    def cmd(self, line):
        self.log(f"> {line[:120]}")
        self.proc.stdin.write(line + "\n")
        self.proc.stdin.flush()
        msgs = []       # Vivado reports the real cause as ERROR: lines
        while True:
            out = self._line()
            if out.startswith("@@OK"):
                return out[5:]
            if out.startswith("@@ERR"):
                err = out[6:].replace(
                    "ERROR: [Common 17-39] 'run_hw_axi' failed due to "
                    "earlier errors.", "").strip(" |:")
                raise AxiError(f"{err}: {'; '.join(msgs)}" if msgs else err)
            if out.startswith("ERROR:") and "Common 17-39" not in out:
                msgs.append(out[7:].strip())
            self.log(out)

    def read(self, addrs):
        res = self.cmd(f"axi_rd {self.axi} {{{' '.join(str(a) for a in addrs)}}}")
        f = res.split()
        n, ms = int(f[0]), int(f[1])
        self.last_ms = ms
        return [int(x, 16) for x in f[2:2 + n]]

    def close(self):
        try:
            self.cmd("close_target")
            self.proc.stdin.close()
            self.proc.wait(timeout=60)
        except Exception:
            self.proc.kill()
        self.tmp.cleanup()


# --------------------------------------------------------------------------
# Simulator: the debugger's memories with the same read-path quirks.

def _ltssm_seq(states):
    """Transition entries for a state sequence starting from reset (0)."""
    out, pre = [], 0
    for s in states:
        out.append(((s & 0x3F) << 8) | (pre & 0x3F))
        pre = s
    return out


SIM_TRAIN_X2 = [0x01, 0x02, 0x04, 0x05, 0x0C, 0x0E, 0x10, 0x12, 0x15, L0,
                # directed speed change to 5 GT/s
                0x1C, 0x1E, 0x1F, 0x1C, 0x1D, 0x20, L0]
SIM_SCENARIOS = {
    "linkup": "x2 at 5 GT/s, one speed-change recovery",
    "x1": "lane 1 receiver not detected, trained x1",
    "gen1": "x2, speed change failed, stays at 2.5 GT/s",
    "flaky": "x2 at 5 GT/s, then repeated recoveries and one link drop",
    "nohost": "no receiver detected on any lane, LTSSM loops in Detect",
    "polling": "receivers seen, nothing received: stuck in Polling",
    "pll": "GTP PLL never locks, reset stuck in PLLLOCK",
    "gtx": "Kintex-7 (GTX) x4 at 5 GT/s",
    "perst": "Detect loops until the host is up, link-up, then a PERST# "
             "and a quick re-train over the older entries",
    "perst2": "as perst, but the re-train repeats the first one exactly",
    "noref": "no REFCLK: every AXI read times out",
    "nodbg": "design without the PCIe JTAG debugger",
}


class SimAxi:
    def __init__(self, scenario):
        if scenario == "nodbg":
            raise RuntimeError("no JTAG-to-AXI core in any device (chain: "
                               "xc7a35t_0); the loaded design was built "
                               "without the PCIe JTAG debugger")
        self.scenario = scenario
        dev, part = (("xc7k325t_0", "xc7k325tffg900-2") if scenario == "gtx"
                     else ("xc7a35t_0", "xc7a35tcpg236-2"))
        self.info = {"device": dev, "part": part, "target": "sim",
                     "chain": dev, "axis": "hw_axi_1"}
        self.last_ms = 0
        self.mem = {}
        for off, _, val in ID_REGS:
            self.mem[ID_BASE + off] = val if val is not None else \
                {1: 0x0001, 5: 0x1001}.get(off, 0)
        reset = GT_RESET["GTP"]["path"]
        lanes = [0x4013, 0x4013]        # receiver present, 64 pclk
        width, speed = 2, 2
        ltssm = SIM_TRAIN_X2
        stale = []                      # entries left from before a reset
        if scenario == "gtx":
            reset = GT_RESET["GTX"]["path"]
            lanes = [0x4013] * 4
            width = 4
            ltssm = [0x01, 0x02, 0x04, 0x05, 0x0C, 0x0E, 0x10, 0x13, 0x15,
                     L0] + SIM_TRAIN_X2[10:]
        elif scenario in ("perst", "perst2"):
            # first session, then PERST#: the write pointer restarts at 0
            # and the older entries stay behind it
            first = SIM_TRAIN_X2 + [0x1C, 0x1D, 0x20, L0] * 8 + \
                [0x1C, 0x00, 0x01, 0x02, 0x00, 0x01]
            if scenario == "perst":     # FPGA up before the host
                first = [0x01] + [0x02, 0x00, 0x01] * 10 + first[1:]
            stale = _ltssm_seq(first)
        elif scenario == "x1":
            lanes = [0x4013, 0x4010]
            ltssm = [0x01, 0x02, 0x04, 0x05, 0x0C, 0x0E, 0x10, 0x11, 0x15,
                     L0, 0x1C, 0x1E, 0x1F, 0x1C, 0x1D, 0x20, L0]
            width = 1
        elif scenario == "gen1":
            ltssm = SIM_TRAIN_X2[:10] + [0x1C, 0x1E, 0x1F, 0x1C, 0x1D, 0x20,
                                         L0, 0x1C, 0x1D, 0x20, L0]
            speed = 1
        elif scenario == "flaky":
            ltssm = SIM_TRAIN_X2 + [0x1C, 0x1D, 0x20, L0] * 5 + \
                [0x1C, 0x00, 0x01, 0x02] + SIM_TRAIN_X2[2:]
        elif scenario == "nohost":
            lanes = [0x4010, 0x4010]
            ltssm = [0x01] + [0x02, 0x00, 0x01] * 200     # saturates
            width, speed = 0, 1
        elif scenario == "polling":
            ltssm = [0x01, 0x02, 0x04, 0x00, 0x01, 0x02, 0x04, 0x00, 0x01,
                     0x02, 0x04]
            width, speed = 0, 1
        elif scenario == "pll":
            reset = GT_RESET["GTP"]["path"][:5]
            lanes, ltssm, width, speed = [0, 0], [], 0, 1
        ents = _ltssm_seq(ltssm)
        if len(ents) > LTSSM_DEPTH:     # write pointer saturates at 511
            ents = ents[:LTSSM_DEPTH - 1] + [ents[-1]]
        ents = ents + stale[len(ents):]
        for i, e in enumerate(ents):
            self.mem[LTSSM_BASE + i] = e
        pre = 0
        for i, s in enumerate(reset):
            self.mem[RESET_BASE + (i % RESET_DEPTH)] = (pre << 8) | s
            pre = s
        for ln, v in enumerate(lanes):
            # attempts 0..2, the 4th slot keeps the latest one
            for i in range(RXDET_DEPTH if v else 0):
                self.mem[RXDET_BASE + (ln << 4) + i] = v
        self.mem[INFO_BASE] = len(lanes)
        self.mem[INFO_BASE + 1] = width
        self.mem[INFO_BASE + 2] = speed
        self.prev_slot = 0              # rxdet RAM address of the last read

    def read(self, addrs):
        out = []
        for a in addrs:
            if self.scenario == "noref":
                raise AxiError(f"after {len(out)} reads at 0x{a:05X}: "
                               "[Labtools 27-3176] hw_axi_1 AXI read timed "
                               "out (simulated)")
            if (a >> 12) == 0x3 and a < ID_BASE:
                # The rxdet RAMs are read on every access (addrb = addr[1:0])
                # but trc_rdt_reg samples rxdet_lane_trace_r one clock before
                # it holds this read: lane from this address, slot from the
                # previous one.
                lane = (a >> 4) & 0xF
                out.append(self.mem.get(RXDET_BASE + (lane << 4)
                                        + self.prev_slot, 0))
            else:
                out.append(self.mem.get(a, 0xDEAD if a >= 0x5000 else 0))
            self.prev_slot = a & 3
        return out

    def close(self):
        pass


# --------------------------------------------------------------------------

@dataclass
class Finding:
    level: str
    kind: str
    text: str
    hint: str = ""


@dataclass
class Diag:
    axi: object
    raw: bool = False
    gt: str = "GTP"
    findings: list = field(default_factory=list)
    result: dict = field(default_factory=dict)
    reads: int = 0

    def add(self, level, kind, text, hint=""):
        self.findings.append(Finding(level, kind, text, hint))

    def rd(self, addrs):
        out = self.axi.read(addrs)
        self.reads += len(out)
        return out

    # -- identification -----------------------------------------------------
    def ident(self):
        t0 = time.time()
        try:
            regs = self.rd([ID_BASE + o for o, _, _ in ID_REGS])
        except AxiError as e:
            self.result["id_error"] = str(e)
            self.add("FAIL", "debugger",
                     "PCIe JTAG debugger does not answer: AXI read failed "
                     f"({e})",
                     "the debugger runs on the PCIe REFCLK by default "
                     "(sys_clk via a BUFG): no REFCLK means no answer.  Is "
                     "the board in a PCIe slot (not a USB/bench adapter) "
                     "with the host powered, CLKREQ#-gated REFCLK enabled, "
                     "and the 100 MHz clock reaching the core's MGTREFCLK?")
            return False
        ms = (time.time() - t0) * 1000 / len(regs)
        self.result["id"] = {n: f"0x{v:04X}" for (o, n, _), v in
                             zip(ID_REGS, regs)}
        bad = [(n, e, v) for (o, n, e), v in zip(ID_REGS, regs)
               if e is not None and v != e]
        print(f"debugger id: slave type 0x{regs[0]:04X}, core type "
              f"0x{regs[2]:04X}, EDA version 0x{regs[5]:04X}, test register "
              f"0x{regs[6]:04X} ({ms:.0f} ms/read)")
        if bad:
            self.add("FAIL", "debugger",
                     "identification registers do not match the PCIe "
                     "debugger: " + ", ".join(f"{n} 0x{v:04X} (expected "
                                              f"0x{e:04X})" for n, e, v in bad),
                     "wrong hw_axi core (--axi), or the AXI path is broken")
            return False
        return True

    # -- live info ----------------------------------------------------------
    def info(self):
        lanes, width, speed = self.rd([INFO_BASE, INFO_BASE + 1,
                                       INFO_BASE + 2])
        self.result["info"] = {"lanes": lanes, "negotiated_width": width,
                               "current_speed": speed}
        sp = {1: "2.5 GT/s", 2: "5.0 GT/s"}.get(speed, f"code {speed}")
        print(f"core: x{lanes}; live link status: "
              + (f"negotiated width x{width}, speed {sp}" if width else
                 f"no negotiated width (link down), speed code {speed}"))
        return lanes, width, speed

    # -- PHY reset sequence -------------------------------------------------
    def reset_trace(self):
        enc = GT_RESET[self.gt]
        st = enc["states"]
        gt = self.gt if self.gt == "GTP" else "GTX/GTH"
        words = self.rd([RESET_BASE + i for i in range(RESET_DEPTH)])
        ents = [((w >> 8) & 0x1F, w & 0x1F) for w in words]   # (pre, cur)
        used = [i for i, (p, c) in enumerate(ents) if p != c]
        stale = 0
        if len(used) < RESET_DEPTH:
            order = [i for i in range(RESET_DEPTH) if ents[i][0] != ents[i][1]]
            # after a core reset the write pointer restarts at 0 and older
            # entries stay behind it: cut at the first break in the chain
            for k in range(1, len(order)):
                if ents[order[k]][0] != ents[order[k - 1]][1]:
                    stale = len(order) - k
                    order = order[:k]
                    break
            wrapped = False
        else:
            # circular buffer, full: the oldest entry follows the one whose
            # successor does not continue its chain
            brk = [i for i in range(RESET_DEPTH)
                   if ents[(i + 1) % RESET_DEPTH][0] != ents[i][1]]
            start = (brk[0] + 1) % RESET_DEPTH if brk else 0
            order = [(start + i) % RESET_DEPTH for i in range(RESET_DEPTH)]
            wrapped = True
        seq = [ents[i] for i in order]
        names = [st.get(c, f"0x{c:X}") for _, c in seq]
        self.result["reset_trace"] = {
            "gt": self.gt, "raw": [f"0x{w:04X}" for w in words],
            "wrapped": wrapped, "stale_entries": stale, "states": names}
        if self.raw:
            print("reset trace raw: " + " ".join(f"{w:04X}" for w in words))
        if not seq:
            print(f"{gt} reset: no transitions recorded")
            self.add("FAIL", "phy-reset",
                     f"the {gt} pipe reset state machine never left IDLE",
                     "pipe reset never released (PCIe core reset / pipe "
                     "clock), or the trace was cleared")
            return None
        last = seq[-1][1]
        print(f"{gt} reset: " + " -> ".join(
            [st.get(seq[0][0], f"0x{seq[0][0]:X}")] + names)
            + (" (trace wrapped)" if wrapped else "")
            + (f" ({stale} older entries before a core reset ignored)"
               if stale else ""))
        runs = sum(1 for p, c in seq if c == 0x1)
        if last == 0x0 and seq[-1][0] in enc["done_from"]:
            self.add("INFO", "phy-reset",
                     f"{gt} reset sequence completed "
                     f"({st[seq[-1][0]]} -> IDLE)"
                     + (f", ran {runs} times" if runs > 1 else ""))
        else:
            self.add("FAIL", "phy-reset",
                     f"{gt} reset sequence stopped in "
                     f"{st.get(last, hex(last))}",
                     enc["hints"].get(last, ""))
        if runs > 1:
            self.add("WARN", "phy-reset",
                     f"{gt} reset sequence started {runs} times",
                     "the PHY was reset again after configuration (link "
                     "down / rate change handling, or a reset glitch)")
        def bad(e):
            return [(p, c) for p, c in seq
                    if c != 0x1 and (p, c) not in GT_RESET[e]["edges"]]
        other = "GTX" if self.gt == "GTP" else "GTP"
        if bad(self.gt):
            hint = (f"the trace fits the {other if other == 'GTP' else 'GTX/GTH'}"
                    f" encoding: use --gt {other}" if not bad(other) else
                    "trace corrupted, or a core reset in the middle")
            self.add("WARN", "phy-reset",
                     f"reset trace has transitions the {gt} state machine "
                     "cannot make: " + ", ".join(
                         f"{p:X}->{c:X}" for p, c in bad(self.gt)[:4]),
                     hint)
        return last

    # -- receiver detection -------------------------------------------------
    def rxdet(self, lanes):
        out = {}
        for ln in range(lanes):
            addrs = []
            for i in range(RXDET_DEPTH):
                a = RXDET_BASE + (ln << 4) + i
                addrs += [a, a]     # first read returns the previous entry
            w = self.rd(addrs)[1::2]
            ents = []
            for i, v in enumerate(w):
                if v == 0:
                    continue
                ents.append({"slot": i, "raw": f"0x{v:04X}",
                             "dur_pclk": v >> 8, "phystatus": (v >> 4) & 1,
                             "rxstatus": v & 7})
            out[ln] = ents
            if self.raw:
                print(f"rxdet lane {ln} raw: " + " ".join(f"{v:04X}" for v in w))
            if not ents:
                print(f"receiver detect lane {ln}: never run")
                continue
            last = ents[-1]
            if not last["phystatus"]:
                txt = "PHY did not answer (no PHYSTATUS)"
            else:
                txt = PIPE_RXSTATUS.get(last["rxstatus"],
                                        f"RXSTATUS {last['rxstatus']}")
            hist = ", ".join(
                (PIPE_RXSTATUS.get(e["rxstatus"], str(e["rxstatus"]))
                 if e["phystatus"] else "no PHYSTATUS")
                .replace("receiver ", "") for e in ents)
            print(f"receiver detect lane {ln}: {txt} "
                  f"({len(ents)} slot(s): {hist}"
                  + ("; slot 3 = latest" if len(ents) == RXDET_DEPTH else "")
                  + ")")
        self.result["rxdet"] = out
        return out

    # -- LTSSM ----------------------------------------------------------------
    def ltssm(self):
        words = []
        chunk = 32
        while len(words) < LTSSM_DEPTH:
            base = LTSSM_BASE + len(words)
            got = self.rd(list(range(base, base + chunk)))
            for w in got:
                if w == 0:
                    break
                words.append(w)
            else:
                continue
            break
        ents = [(w & 0x3F, (w >> 8) & 0x3F) for w in words]     # (pre, cur)
        # Each entry's "pre" is the previous entry's "cur".  A core reset
        # (sys_rst_n / PERST#) restarts the write pointer at 0 but leaves
        # the older entries behind it: cut at the first break.  With a full
        # trace the last slot is overwritten by every later transition, so
        # a break before it is expected.
        stale = 0
        for k in range(1, len(ents)):
            if k == LTSSM_DEPTH - 1:
                break
            if ents[k][0] != ents[k - 1][1]:
                stale = len(ents) - k
                ents, words = ents[:k], words[:k]
                break
        saturated = len(ents) == LTSSM_DEPTH
        self.result["ltssm"] = {
            "raw": [f"0x{w:04X}" for w in words], "saturated": saturated,
            "stale_entries": stale,
            "states": [ltssm_name(c) for _, c in ents]}
        if self.raw:
            print("ltssm raw: " + " ".join(f"{w:04X}" for w in words))
        if stale:
            self.add("INFO", "ltssm",
                     f"LTSSM trace restarted by a core reset (sys_rst_n / "
                     f"PERST#): {stale} older entries ignored",
                     "the trace covers the time since the last PERST#; "
                     "the earlier link history is lost")
        return ents, saturated

    def ltssm_report(self, ents, saturated, lanes, width, speed, rx):
        if not ents:
            print("LTSSM: no transitions recorded")
            self.add("FAIL", "ltssm", "LTSSM never left its reset state",
                     "the PCIe core is held in reset (GTP reset sequence "
                     "not done, or user clock not running)")
            return
        # Print, folding runs of a repeated cycle.
        print(f"LTSSM: {len(ents)} transitions"
              + (" (trace full: transitions 511.. overwrite the last slot)"
                 if saturated else ""))
        def nm(s):
            return f"{ltssm_name(s)} ({s:02X})"
        lines, i = [], 0
        codes = [c for _, c in ents]
        while i < len(codes):
            for period in (1, 2, 3, 4):
                pat = codes[i:i + period]
                n = 1
                while codes[i + n * period:i + (n + 1) * period] == pat:
                    n += 1
                if n >= 3 and len(pat) == period:
                    lines.append(f"[{' -> '.join(map(nm, pat))}] x{n}")
                    i += n * period
                    break
            else:
                lines.append(nm(codes[i]))
                i += 1
        print("  " + nm(ents[0][0]))
        for s in lines:
            print("  -> " + s)

        groups = [ltssm_group(c) for _, c in ents]
        last = ents[-1][1]
        last_g = ltssm_group(last)
        furthest = max(groups, key=lambda g: PROGRESS.get(g, -1))
        link_ups = sum(1 for p, c in ents if c == L0 and
                       ltssm_group(p) == "Configuration")
        recov = sum(1 for p, c in ents
                    if p == L0 and ltssm_group(c) == "Recovery")
        speed_chg = sum(1 for p, c in ents if c == 0x1E)
        drops = sum(1 for p, c in ents if ltssm_group(c) == "Detect" and
                    ltssm_group(p) in ("L0", "L1", "Recovery",
                                       "Configuration"))
        poll_fail = sum(1 for p, c in ents if ltssm_group(c) == "Detect" and
                        ltssm_group(p) in ("Polling", "Compliance"))
        compl = sum(1 for p, c in ents if c == 0x06)
        hot = sum(1 for p, c in ents if c == 0x21)
        disabled = sum(1 for p, c in ents if c == 0x22)
        cfg_w = [c - 0x10 for p, c in ents if 0x11 <= c <= 0x14]
        stats = {"final": ltssm_name(last), "furthest": furthest,
                 "link_ups": link_ups, "l0_to_recovery": recov,
                 "speed_changes": speed_chg, "link_drops": drops,
                 "polling_to_detect": poll_fail, "compliance": compl,
                 "hot_reset": hot, "disabled": disabled,
                 "config_complete_width": [1 << (w - 1) for w in cfg_w]}
        self.result["ltssm"]["stats"] = stats
        print(f"  final state: {ltssm_name(last)}; link-ups {link_ups}, "
              f"L0->Recovery {recov}, speed changes {speed_chg}, link drops "
              f"{drops}")

        sp = {1: "2.5 GT/s", 2: "5.0 GT/s"}.get(speed, f"speed code {speed}")
        if width and link_ups and last_g not in ("L0", "L1", "Recovery"):
            # The core reports a live link but the trace ends elsewhere: a
            # core reset restarted the trace and the new entries repeat the
            # older ones, so the chain check could not find the restart.
            self.add("WARN", "ltssm",
                     f"trace ends in {ltssm_name(last)} but the core reports "
                     f"a live x{width} link",
                     "the trace was probably restarted by a core reset "
                     "(PERST#) and its tail is from before it; the counts "
                     "above include the older session")
            last_g = "L0"
        if last_g in ("L0", "L1") or (last_g == "Recovery" and link_ups):
            self.add("INFO", "link", "link up: "
                     + (f"{ltssm_name(last)}, " if ltssm_group(last) in
                        ("L0", "L1", "Recovery") else "")
                     + f"x{width} at {sp}")
            if width and width < lanes:
                miss = [ln for ln, e in rx.items()
                        if e and e[-1]["rxstatus"] != 3]
                self.add("WARN", "link",
                         f"link trained x{width} of x{lanes}"
                         + (f"; no receiver on lane(s) "
                            f"{', '.join(map(str, miss))}" if miss else ""),
                         "a lane did not train: check that lane's TX/RX "
                         "pair and AC caps, or the host slot width")
            if speed == 1 and speed_chg:
                self.add("WARN", "link", "link runs at 2.5 GT/s although a "
                         f"speed change was attempted {speed_chg} time(s)",
                         "the 5 GT/s attempt failed: signal integrity, "
                         "REFCLK jitter")
            elif speed == 1:
                self.add("INFO", "link", "link runs at 2.5 GT/s and no "
                         "speed change was attempted: the core or the host "
                         "is Gen1-only")
        elif link_ups:
            self.add("FAIL", "link",
                     f"link was up {link_ups} time(s) but is now "
                     f"{ltssm_name(last)}",
                     "link lost: host reset/power-down, or signal integrity")
        elif last_g in ("Detect",) and furthest == "Detect":
            self.add("FAIL", "link",
                     "no link partner: LTSSM never left Detect",
                     "receiver detection never saw the host's RX "
                     "terminations: board not in a slot, host port off, or "
                     "TX lanes (incl. AC caps) open")
        elif furthest in ("Polling", "Compliance"):
            self.add("FAIL", "link",
                     f"training stuck in Polling ({poll_fail} Polling -> "
                     "Detect timeouts)",
                     "host RX terminations seen but no training sets "
                     "received: check the RX lanes from the host, REFCLK "
                     "(same 100 MHz as the host), lane P/N swaps between "
                     "TX and RX")
        else:
            self.add("FAIL", "link",
                     f"link did not reach L0 (furthest {furthest}, final "
                     f"{ltssm_name(last)})",
                     "configuration failed: lane numbering or width "
                     "negotiation with the host")
        if recov > speed_chg + 1:
            self.add("WARN", "link",
                     f"{recov} L0 -> Recovery transitions ({speed_chg} "
                     "for speed changes)",
                     "the link retrained repeatedly: signal integrity, "
                     "REFCLK, or power-management (ASPM) activity")
        if drops:
            self.add("WARN", "link", f"link dropped to Detect {drops} time(s)",
                     "host reset/rescan, or the link failed")
        if compl:
            self.add("WARN", "link",
                     f"Polling.Compliance entered {compl} time(s)",
                     "a lane saw no exit from electrical idle: an RX lane "
                     "is open, or the host is a compliance load")
        if saturated:
            self.add("INFO", "ltssm",
                     "LTSSM trace is full (512): later transitions only "
                     "update the last slot; a PERST# or an FPGA reload "
                     "restarts it")

    def report(self):
        print()
        print("=" * 78)
        print("PCIe diagnostics result")
        print("=" * 78)
        order = {"FAIL": 0, "WARN": 1, "INFO": 2}
        for f in sorted(self.findings, key=lambda f: order[f.level]):
            print(f"[{f.level}] {f.kind}: {f.text}")
            if f.hint:
                print(f"    {f.hint}")
        nf = sum(f.level == "FAIL" for f in self.findings)
        nw = sum(f.level == "WARN" for f in self.findings)
        print(f"\n{nf} FAIL, {nw} WARN ({self.reads} AXI reads)")
        self.result["findings"] = [f.__dict__ for f in self.findings]
        return nf

    def run(self):
        if not self.ident():
            return
        lanes, width, speed = self.info()
        self.reset_trace()
        rx = self.rxdet(lanes)
        ents, sat = self.ltssm()
        self.ltssm_report(ents, sat, lanes, width, speed, rx)


def main():
    ap = argparse.ArgumentParser(
        description=__doc__.split("\n\n")[0],
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="simulation scenarios:\n" + "\n".join(
            f"  {k:8} {v}" for k, v in SIM_SCENARIOS.items()))
    ap.add_argument("--vivado", default=os.path.join(VIVADO, "bin", "vivado"))
    ap.add_argument("--url", default="",
                    help="hw_server url, e.g. localhost:3121 (default: "
                         "connect or launch locally)")
    ap.add_argument("--hw-target", default="",
                    help="hw_target filter, e.g. '*210249BAF11D' (default: "
                         "first target)")
    ap.add_argument("--device", default="*",
                    help="hw_device filter (default: the first device in "
                         "the chain with a JTAG-to-AXI core)")
    ap.add_argument("--gt", choices=["auto", "GTP", "GTX", "GTH"],
                    default="auto",
                    help="GT type for the reset trace encoding (default: "
                         "from the part; GTH uses the GTX encoding)")
    ap.add_argument("--axi", default="", help="hw_axi core (default: first)")
    ap.add_argument("--raw", action="store_true", help="print raw words")
    ap.add_argument("--json", help="write raw and decoded results here")
    ap.add_argument("--simulate", choices=sorted(SIM_SCENARIOS),
                    help="run against a simulated debugger")
    ap.add_argument("-v", "--verbose", action="store_true")
    args = ap.parse_args()

    t0 = time.time()
    try:
        if args.simulate:
            axi = SimAxi(args.simulate)
        else:
            print("starting Vivado hardware manager ...", flush=True)
            axi = VivadoAxi(args.vivado, args.url, args.hw_target,
                            args.device, args.axi, args.verbose)
    except (RuntimeError, AxiError) as e:
        print(f"error: {e}", file=sys.stderr)
        return 2
    part = axi.info.get("part", "")
    gt = gt_family(part) if args.gt == "auto" else args.gt
    if gt == "GTH":
        gt = "GTX"
    if gt is None:
        print(f"note: GT type of part {part!r} unknown, decoding the reset "
              "trace as GTX/GTH; use --gt to pick")
        gt = "GTX"
    print(f"target: {axi.info.get('target')} device {axi.info.get('device')} "
          f"({part}, {'GTP' if gt == 'GTP' else 'GTX/GTH'}) axi "
          f"{axi.info.get('axis')} ({time.time() - t0:.1f} s)")
    d = Diag(axi, raw=args.raw, gt=gt)
    try:
        d.run()
    except AxiError as e:
        d.add("FAIL", "debugger", f"AXI read failed mid-way: {e}")
    finally:
        axi.close()
    nf = d.report()
    if args.json:
        with open(args.json, "w") as fh:
            json.dump(d.result, fh, indent=2)
    return 1 if nf else 0


if __name__ == "__main__":
    sys.exit(main())
