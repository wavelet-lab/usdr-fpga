#!/usr/bin/env python3
"""RTL checks of firc programs: interpolator schedules without idle rows, and long decimators.

For every interpolator configuration two programs are compiled, the padded one (--pad-idle)
and the compact one (default), and both are run in a
simulation of the real reconf_dsp_fir RTL on the same input samples. The two output sample
streams must be identical.

Each program is simulated in several traffic modes:
    paced   BACKPRESSURE=1, one input sample every fdsp/fin clocks, sink always ready:
            the hardware operating point
    full    BACKPRESSURE=1, input always valid, sink always ready
    rand    BACKPRESSURE=1, random input gaps and random sink stalls
    nobp    BACKPRESSURE=0, paced input, sink always ready. Not run by default: without
            backpressure a tile that emits two results back to back overruns the next one
            (alarm_ovf), which is what the idle rows were there to avoid.

The startup differs between two programs (every tile forwards a few raw samples before its
program starts), so the streams are aligned by a constant offset first and then compared
sample by sample.

Decimators (--dec, run by default after the interpolators) are compared sample by sample with
the exact integer filter, every stage rounded half up and the output saturated to 16 bits:
symmetric decimators that need the STEP layout (longer than the delay lines) at several clock
ratios, and every configuration with a /3 or /5 stage at its default ratio.

Needs iverilog, or Verilator 5 with --sim verilator. The test bench is test_firc_rtl_tb.v next
to this script; it is built once per RTL variant (family, BACKPRESSURE) and every run executes
that build with its own settings. Verilator is far faster on the long decimators; it is
two-state, so registers and memories without a reset start with random values instead of X.
The RTL is taken from the repository this script is in (../..); --rtl DIR or USDR_FPGA_DIR
selects another usdr-fpga tree. The RTL tree is only read.
"""
import argparse
import concurrent.futures
import os
import random
import shutil
import subprocess
import sys
import tempfile

try:
    import numpy as np          # optional: the exact model of long decimators is far faster with it
except ImportError:
    np = None

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.normpath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, HERE)

from fircomp import Backend, FirError, Target, compile_chain, load_library  # noqa: E402

RTL_FILES = [
    "lib/dsp/reconf_dsp_fir.v",
    "lib/dsp/reconf_dsp_elem.v",
    "lib/mem/srl_ra.v",
    "lib/mem/axis_fifo_trd.v",
    "lib/bus/axis_opt_pipeline.v",
    "lib/xilinx/dsp48e1_pipeline.v",
    "lib/xilinx/dsp48e2_pipeline.v",
    "sym/xilinx/DSP48E1.v",
    "sym/xilinx/DSP48E2.v",
    "sym/xilinx/SRL16E.v",
    "sym/xilinx/SRLC32E.v",
]

# test bench: module tb, see the header of the file
TB_FILE = os.path.join(HERE, "test_firc_rtl_tb.v")

MODES = {
    # name: (BACKPRESSURE, IMODE, OMODE)
    "paced": (1, 1, 0),
    "nobp": (0, 1, 0),
    "full": (1, 0, 0),
    "rand": (1, 2, 1),
}


# Simulator ("iverilog" or "verilator") and its command line per (ULTRA_SCALE, BACKPRESSURE):
# the test bench is built once per RTL variant before the runs start, a run only executes it.
SIM = {"kind": "iverilog", "cmd": {}}


def build_sim(work, srcs, variants, maxn, threads):
    """Build the test bench once per (us, bp). Returns an error text or None."""
    def build(v):
        us, bp = v
        d = os.path.join(work, "tb_%s_bp%d" % ("us" if us else "7s", bp))
        os.makedirs(d, exist_ok=True)
        if SIM["kind"] == "verilator":
            cmd = ["verilator", "--binary", "--timing", "-Wno-fatal", "-Wno-lint", "-Wno-style", "-DSYM",
                   "--x-assign", "unique", "--x-initial", "unique", "-O3", "--top-module", "tb",
                   "-GULTRA_SCALE=%d" % us, "-GBACKPRESSURE=%d" % bp, "-GMAXN=%d" % maxn,
                   "--Mdir", "obj", "-o", "tb", "-j", str(threads), TB_FILE] + srcs
            # uninitialised registers and memories start with random values (no X in two-state)
            run = [os.path.join(d, "obj", "tb"), "+verilator+rand+reset+2"]
        else:
            cmd = ["iverilog", "-g2012", "-DSYM", "-s", "tb", "-o", "tb.out",
                   "-Ptb.ULTRA_SCALE=%d" % us, "-Ptb.BACKPRESSURE=%d" % bp, "-Ptb.MAXN=%d" % maxn, TB_FILE] + srcs
            run = ["vvp", "-n", os.path.join(d, "tb.out")]
        r = subprocess.run(cmd, cwd=d, capture_output=True, text=True)
        if r.returncode != 0:
            return "%s build failed (%s):\n%s" % (SIM["kind"], d, (r.stderr or r.stdout)[-3000:])
        SIM["cmd"][v] = run
        return None
    with concurrent.futures.ThreadPoolExecutor(max_workers=len(variants)) as ex:
        for err in ex.map(build, sorted(variants)):
            if err:
                return err
    return None


def simulate(d, us, bp, nin, ratio, imode, omode, drain, timeout):
    """Run the test bench in directory d (it holds the .hex files). Returns (error, stdout)."""
    cmd = SIM["cmd"][(us, bp)] + ["+nin=%d" % nin, "+period=%d" % ratio, "+imode=%d" % imode, "+omode=%d" % omode,
                                  "+drain=%d" % drain, "+timeout=%d" % timeout]
    if SIM["kind"] == "verilator":
        cmd.append("+verilator+seed+%d" % (nin % 1000 + 1))
    r = subprocess.run(cmd, cwd=d, capture_output=True, text=True)
    if not any(l.startswith("RESULT") for l in r.stdout.splitlines()):
        return "SIM FAILED: " + (r.stdout + r.stderr)[-600:], ""
    return None, r.stdout


def align(pad, cmp_, skip, max_off, window=96):
    """Offset d with cmp_[k + d] == pad[k] over a window after the startup, or None."""
    if len(pad) < skip + window:
        return None
    ref = pad[skip:skip + window]
    for d in sorted(range(-max_off, max_off + 1), key=abs):
        if skip + d < 0 or skip + d + window > len(cmp_):
            continue
        if cmp_[skip + d:skip + d + window] == ref:
            return d
    return None


def run_case(job):
    name, mode, us, ratio, nin, interp, pad_hex, cmp_hex, samples_hex, srcs, work = job
    d = os.path.join(work, "%s_%s_%s" % (name, "us" if us else "7s", mode))
    os.makedirs(d, exist_ok=True)
    for fn, data in (("pad.hex", pad_hex), ("cmp.hex", cmp_hex), ("samples.hex", samples_hex)):
        with open(os.path.join(d, fn), "w") as f:
            f.write(data)
    bp, imode, omode = MODES[mode]
    err, out = simulate(d, us, bp, nin, ratio, imode, omode, 40 * ratio + 4000, nin * ratio * 6 + 100000)
    if err:
        return name, mode, us, err
    res = [l for l in out.splitlines() if l.startswith("RESULT")]
    kv = dict(x.split("=") for x in res[0].split()[1:])
    pad = [int(x) for x in open(os.path.join(d, "pad.out")).read().split()]
    cmp_ = [int(x) for x in open(os.path.join(d, "cmp.out")).read().split()]
    if kv["timeout"] != "0":
        return name, mode, us, "FAIL: timeout, %s" % res[0]
    if kv["alarm_pad"] != "0" or kv["alarm_cmp"] != "0":
        return name, mode, us, "FAIL: alarm_ovf pad=%s compact=%s" % (kv["alarm_pad"], kv["alarm_cmp"])
    want = nin * interp
    for label, s in (("padded", pad), ("compact", cmp_)):
        if abs(len(s) - want) > 40 * interp + 64:
            return name, mode, us, "FAIL: %s program gave %d outputs for %d inputs (x%d)" % (label, len(s), nin, interp)
    skip = 24 * interp + 64
    off = align(pad, cmp_, skip, 20 * interp + 64)
    if off is None:
        return name, mode, us, "FAIL: streams do not align (%d / %d outputs)" % (len(pad), len(cmp_))
    n = min(len(pad) - skip, len(cmp_) - skip - off) - 8 * interp
    a, b = pad[skip:skip + n], cmp_[skip + off:skip + off + n]
    bad = [k for k in range(n) if a[k] != b[k]]
    if bad:
        k = bad[0]
        return name, mode, us, "FAIL: %d of %d samples differ, first at %d: padded %d, compact %d" % (
            len(bad), n, skip + k, a[k], b[k])
    if n < 8 * interp or sum(1 for v in a if v != 0) < n // 2 or len(set(a)) < min(n, 50) // 2:
        return name, mode, us, "FAIL: compared stream is too short or trivial (%d samples)" % n
    return name, mode, us, "ok   %6d samples identical (offset %d, %s clocks)" % (n, off, kv["clocks"])


def dec_model(chain, x):
    """Exact output of a chain of decimating stages, one stream per combination of the
    decimation phases of the stages (the hardware picks one of them)."""
    if np is not None:
        outs = [np.array(x, dtype=np.int64)]
        for stage in chain:
            h = np.array(stage.impulse(), dtype=np.int64)
            nxt = []
            for v in outs:
                y = (np.convolve(v, h)[:len(v)] + 65536) >> 17
                nxt += [y[p::stage.decim] for p in range(stage.decim)]
            outs = nxt
        return [np.clip(o, -32768, 32767).tolist() for o in outs]
    outs = [x]
    for stage in chain:
        h = stage.impulse()
        nxt = []
        for x in outs:
            for p in range(stage.decim):
                nxt.append([(sum(h[k] * x[i - k] for k in range(max(0, i - len(x) + 1), min(len(h), i + 1))) + 65536) >> 17
                            for i in range(p, len(x), stage.decim)])
        outs = nxt
    return [[max(-32768, min(32767, v)) for v in o] for o in outs]


def run_dec_case(job):
    name, mode, us, ratio, nin, chain, hexs, samples, srcs, work = job
    if hexs is None:
        return name, mode, us, "FAIL: does not compile: %s" % samples
    d = os.path.join(work, "%s_%s_%s" % (name, "us" if us else "7s", mode))
    os.makedirs(d, exist_ok=True)
    shex = "\n".join("%04x" % (v & 0xffff) for v in samples) + "\n"
    for fn, data in (("pad.hex", hexs), ("cmp.hex", hexs), ("samples.hex", shex)):
        with open(os.path.join(d, fn), "w") as f:
            f.write(data)
    bp, imode, omode = MODES[mode]
    err, out = simulate(d, us, bp, nin, ratio, imode, omode, 4000, nin * ratio * 8 + 100000)
    if err:
        return name, mode, us, err
    res = [l for l in out.splitlines() if l.startswith("RESULT")]
    kv = dict(x.split("=") for x in res[0].split()[1:])
    if kv["timeout"] != "0" or kv["alarm_pad"] != "0":
        return name, mode, us, "FAIL: %s" % res[0]
    out = [int(x) for x in open(os.path.join(d, "pad.out")).read().split()]
    skip = 80                                   # start-up: raw samples, then half-filled filters
    n = len(out) - skip - 16
    if n < 100:
        return name, mode, us, "FAIL: only %d outputs for %d inputs" % (len(out), nin)
    got = out[skip:skip + n]
    for ref in dec_model(chain, samples):
        for off in range(-48, 64):
            if skip + off >= 0 and ref[skip + off:skip + off + n] == got:
                if len(set(got)) < n // 4:
                    return name, mode, us, "FAIL: compared stream is trivial"
                return name, mode, us, "ok   %6d samples equal to the exact filter (%d saturated)" % (
                    n, sum(1 for v in got if v in (-32768, 32767)))
    return name, mode, us, "FAIL: output is not the filter response"


def dec_jobs(lib, args, srcs, work):
    """Symmetric decimators the regular layouts cannot hold, at several fdsp / fin, and the
    configurations with a /3 or /5 stage at their default ratio."""
    rng = random.Random(11)
    cases = []          # name, chain, fdsp / fin, overdrive, STEP only
    for st in lib.filters.values():
        if not st.is_interp and st.kind == "symmetric" and 2 * len(st.coeffs) + st.decim - 1 > Target().ad_depth:
            cases += [("%s@%d" % (st.name, r), [st], r, True, True) for r in (1, 2, 3, 5)]
    for c in lib.configs.values():
        if c.interp == 1 and len(c.chain) > 1 and any(st.decim % 2 for st in c.chain):
            cases.append((c.name, c.chain, int(c.ratio), False, False))
    jobs = []
    for name, chain, ratio, overdrive, step_only in cases:
        if args.k and args.k not in name:
            continue
        decim = 1
        for st in chain:
            decim *= st.decim
        for us in (True, False):
            target = Target(ultrascale=us)
            try:
                prog = compile_chain(chain, target, 1000e6, 1000e6 / ratio)
            except FirError as e:
                if not step_only:
                    jobs.append((name, "-", int(us), ratio, 0, chain, None, str(e), srcs, work))
                continue
            if step_only and prog.layouts[0].strategy.name != "STEP":
                continue
            stream = Backend(target).load_stream(prog)
            nin = args.nin or max(2400, 280 * decim)
            # single stages: the second half overdrives the filter and the output saturates.
            # Chains stay inside the range, the stages between do not saturate.
            high = 30000 if overdrive else 9000
            samples = [max(-32768, min(32767, rng.randint(-6000, 6000) +
                                       (9000 if k < nin // 2 else high) * ((k // 37) % 2 * 2 - 1) * (k % 5 != 0)))
                       for k in range(nin)]
            hexs = "\n".join("%02x" % v for v in stream) + "\n"
            for mode in args.modes.split(","):
                jobs.append((name, mode, int(us), ratio, nin, chain, hexs, samples, srcs, work))
    return jobs


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--rtl", default=os.environ.get("USDR_FPGA_DIR", REPO),
                    help="usdr-fpga source tree (default: USDR_FPGA_DIR, else this repository)")
    ap.add_argument("-k", metavar="SUBSTR", help="only cases whose name contains SUBSTR")
    ap.add_argument("--modes", default="paced,full,rand")
    ap.add_argument("--nin", type=int, default=0, help="input samples per run (default: by ratio)")
    ap.add_argument("--work", help="keep simulation files in this directory")
    ap.add_argument("--dec", action="store_true", help="only the long decimators")
    ap.add_argument("--int", dest="interp", action="store_true", help="only the interpolators")
    ap.add_argument("--sim", choices=("iverilog", "verilator"), default="iverilog",
                    help="simulator: iverilog (four-state, default) or verilator (much faster on long runs)")
    ap.add_argument("-j", type=int, default=os.cpu_count())
    args = ap.parse_args()
    rtl = os.path.expanduser(args.rtl)
    srcs = [os.path.join(rtl, f) for f in RTL_FILES]
    missing = [f for f in srcs + [TB_FILE] if not os.path.isfile(f)]
    if missing or not shutil.which(args.sim):
        sys.exit("%s or RTL files missing: %s" % (args.sim, ", ".join(missing)))
    SIM["kind"] = args.sim

    lib = load_library(os.path.join(HERE, "fir_filters.py"))
    fdsp = 1000e6
    # (name, chain, fdsp/fin): every interpolator configuration at its default ratio ...
    cases = [(c.name, c.chain, c.ratio) for c in lib.configs.values() if c.interp > 1 and c.decim == 1]
    # ... and stages with spare clocks, where the padding was largest
    for fn, ratios in (("int2_0", (3, 5, 9, 17, 40)), ("int2_0c", (3, 6, 20)), ("int2_1", (3, 5, 6, 10, 64)),
                       ("int2_2", (3, 5, 16)), ("int2_3", (2, 3, 8)), ("int2_4", (2, 4)),
                       ("int3_47", (6, 9, 16, 31)), ("int3_59", (7, 12, 32)), ("int3_65", (6, 20)), ("int3_81", (8, 24, 30)),
                       ("int3_18r", (3, 4, 7, 12, 32)),
                       ("int8_lin", (8, 16, 32, 50)), ("int16_lin", (16, 32, 48)), ("int32_lin", (32, 64))):
        for r in ratios:
            cases.append(("%s@%d" % (fn, r), [lib.filters[fn]], r))

    rng = random.Random(7)
    work = args.work or tempfile.mkdtemp(prefix="firc_rtl_")
    jobs, same = [], []
    for name, chain, ratio in cases:
        if (args.k and args.k not in name) or (args.dec and not args.interp):
            continue
        interp = 1
        for s in chain:
            interp *= s.interp
        for us in (True, False):
            target = Target(ultrascale=us)
            be = Backend(target)
            try:
                pad = be.load_stream(compile_chain(chain, target, fdsp, fdsp / ratio, pad_idle=True))
                cmp_ = be.load_stream(compile_chain(chain, target, fdsp, fdsp / ratio, pad_idle=False))
            except FirError:
                continue
            if pad == cmp_:
                same.append("%s/%s" % (name, "us" if us else "7s"))
                continue
            nin = args.nin or max(70, min(400, 20000 // interp))
            samples = [rng.randint(-6000, 6000) + int(9000 * ((k // 37) % 2 * 2 - 1) * (k % 5 != 0)) for k in range(nin)]
            hx = lambda data: "\n".join("%02x" % v for v in data) + "\n"
            shex = "\n".join("%04x" % (v & 0xffff) for v in samples) + "\n"
            for mode in args.modes.split(","):
                jobs.append((name, mode, int(us), int(ratio), nin, interp, hx(pad), hx(cmp_), shex, srcs, work))

    djobs = [] if (args.interp and not args.dec) else dec_jobs(lib, args, srcs, work)
    print("%d interpolator simulations (%d programs are the same with and without padding: nothing to compare), "
          "%d decimator simulations" % (len(jobs), len(same), len(djobs)))
    runs = [(j[1], j[2], j[4]) for j in jobs + djobs if j[1] in MODES]
    if runs:
        variants = {(us, MODES[mode][0]) for mode, us, _ in runs}
        err = build_sim(work, srcs, variants, max(n for _, _, n in runs), max(1, args.j // len(variants)))
        if err:
            sys.exit(err)
    fails = 0
    with concurrent.futures.ProcessPoolExecutor(max_workers=args.j) as ex:   # forked: they see SIM
        for run, batch in ((run_case, jobs), (run_dec_case, djobs)):
            for name, mode, us, msg in ex.map(run, batch):
                print("%-14s %-3s %-5s %s" % (name, "US" if us else "7S", mode, msg))
                fails += not msg.startswith("ok")
    jobs = jobs + djobs
    if not args.work and not fails:
        shutil.rmtree(work, ignore_errors=True)
    else:
        print("simulation files: %s" % work)
    print("----\n%s: %d of %d simulations passed" % ("FAILED" if fails else "PASSED", len(jobs) - fails, len(jobs)))
    return 1 if fails else 0


if __name__ == "__main__":
    sys.exit(main())
