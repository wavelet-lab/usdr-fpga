#!/usr/bin/env python3
"""RTL checks of firc programs: interpolator schedules without idle rows, and long decimators.

For every interpolator configuration two programs are compiled, the padded one (--pad-idle)
and the compact one (default), and both are run in an iverilog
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

Needs iverilog. The RTL is taken from the repository this script is in (../..); --rtl DIR or
USDR_FPGA_DIR selects another usdr-fpga tree. The RTL tree is only read.
"""
import argparse
import concurrent.futures
import os
import random
import shutil
import subprocess
import sys
import tempfile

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

TB = r"""
`timescale 1ns/100ps
// One filter instance with its own microcode, AXI-S source and sink. Outputs go to a file.
module fir_run #(
    parameter ULTRA_SCALE = 1,
    parameter BACKPRESSURE = 1,
    parameter STAGES = 8,
    parameter CFG_BYTES = 1280,
    parameter NIN = 100,
    parameter PERIOD = 2,
    parameter SEED = 1,
    parameter CFG_FILE = "",
    parameter OUT_FILE = ""
)(
    input clk,
    input rst,
    input cfg_valid,
    input integer cfg_idx,
    input integer imode,      // 0 always valid, 1 one sample per PERIOD clocks, 2 random gaps
    input integer omode,      // 0 always ready, 1 random
    output reg done,
    output integer ocnt,
    output reg alarm
);
    reg [7:0]  cfg [0:CFG_BYTES-1];
    reg [15:0] smp [0:NIN-1];
    integer fd, seed, icnt, credit, tick;
    initial begin
        $readmemh(CFG_FILE, cfg);
        $readmemh("samples.hex", smp);
        fd = $fopen(OUT_FILE, "w");
        seed = SEED; icnt = 0; ocnt = 0; credit = 0; tick = 0; done = 0; alarm = 0;
    end

    reg         ivalid = 1'b0;
    reg  [15:0] idata;
    wire        iready, ovalid;
    wire [15:0] odata;
    reg         oready = 1'b1;
    wire [STAGES-1:0] ovf;

    reconf_dsp_fir #(.IN_WIDTH(16), .CHANS(1), .OUT_WIDTH(16), .CFG_WIDTH(8), .STAGES(STAGES),
                     .BACKPRESSURE(BACKPRESSURE), .HAS_C_PORT(1), .ULTRA_SCALE(ULTRA_SCALE), .ROUNDING(1)) fir (
        .rst(rst), .clk(clk),
        .in_valid(ivalid), .in_data(idata), .in_channel(1'b0), .in_ready(iready),
        .out_valid(ovalid), .out_data(odata), .out_channel(), .out_ready(oready),
        .cfg_valid(cfg_valid), .cfg_data(cfg[cfg_idx < CFG_BYTES ? cfg_idx : 0]),
        .cfg_e_omux({STAGES{1'b0}}), .alarm_ovf(ovf));

    reg go;
    always @(posedge clk) begin
        if (rst) begin
            ivalid <= 1'b0;
        end else begin
            tick = tick + 1;
            if (tick % PERIOD == 0) credit = credit + 1;
            if (!ivalid || iready) begin
                if (ivalid && iready) icnt = icnt + 1;
                go = (icnt < NIN) && ((imode == 0) ? 1'b1 : (imode == 1) ? (credit > 0) : (($urandom(seed) % 100) < 60));
                if (go && imode == 1) credit = credit - 1;
                ivalid <= go;
                idata  <= go ? smp[icnt] : 16'hxxxx;
            end
            oready <= (omode == 0) ? 1'b1 : (($urandom(seed) % 100) < 70);
            if (ovalid && oready) begin
                $fdisplay(fd, "%0d", $signed(odata));
                ocnt = ocnt + 1;
            end
            if (|ovf) alarm <= 1'b1;
            if (icnt >= NIN) done <= 1'b1;
        end
    end
endmodule

module tb;
    parameter ULTRA_SCALE = 1;
    parameter BACKPRESSURE = 1;
    parameter NIN = 100;
    parameter PERIOD = 2;
    parameter IMODE = 0;
    parameter OMODE = 0;
    parameter DRAIN = 4000;
    parameter TIMEOUT = 4000000;

    reg clk = 1'b0;
    always #4 clk = ~clk;
    reg rst = 1'b1;
    reg cfg_valid = 1'b0;
    integer cfg_idx = 0;
    wire done_a, done_b, alarm_a, alarm_b;
    integer ocnt_a, ocnt_b;

    fir_run #(.ULTRA_SCALE(ULTRA_SCALE), .BACKPRESSURE(BACKPRESSURE), .NIN(NIN), .PERIOD(PERIOD), .SEED(11),
              .CFG_FILE("pad.hex"), .OUT_FILE("pad.out")) a (
        .clk(clk), .rst(rst), .cfg_valid(cfg_valid), .cfg_idx(cfg_idx), .imode(IMODE), .omode(OMODE),
        .done(done_a), .ocnt(ocnt_a), .alarm(alarm_a));
    fir_run #(.ULTRA_SCALE(ULTRA_SCALE), .BACKPRESSURE(BACKPRESSURE), .NIN(NIN), .PERIOD(PERIOD), .SEED(23),
              .CFG_FILE("cmp.hex"), .OUT_FILE("cmp.out")) b (
        .clk(clk), .rst(rst), .cfg_valid(cfg_valid), .cfg_idx(cfg_idx), .imode(IMODE), .omode(OMODE),
        .done(done_b), .ocnt(ocnt_b), .alarm(alarm_b));

    integer t;
    initial begin
        @(posedge clk);
        for (cfg_idx = 0; cfg_idx < 1280; cfg_idx = cfg_idx + 1) begin
            #1 cfg_valid = 1'b1;
            @(posedge clk);
        end
        #1 cfg_valid = 1'b0;
        #41 rst = 1'b0;
        t = 0;
        while (!(done_a && done_b) && t < TIMEOUT) begin @(posedge clk); t = t + 1; end
        repeat (DRAIN) @(posedge clk);
        $display("RESULT timeout=%0d alarm_pad=%0d alarm_cmp=%0d out_pad=%0d out_cmp=%0d clocks=%0d",
                 !(done_a && done_b), alarm_a, alarm_b, ocnt_a, ocnt_b, t);
        $finish;
    end
endmodule
"""

MODES = {
    # name: (BACKPRESSURE, IMODE, OMODE)
    "paced": (1, 1, 0),
    "nobp": (0, 1, 0),
    "full": (1, 0, 0),
    "rand": (1, 2, 1),
}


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
    for fn, data in (("pad.hex", pad_hex), ("cmp.hex", cmp_hex), ("samples.hex", samples_hex), ("tb.v", TB)):
        with open(os.path.join(d, fn), "w") as f:
            f.write(data)
    bp, imode, omode = MODES[mode]
    drain = 40 * ratio + 4000
    cmd = ["iverilog", "-g2012", "-DSYM", "-s", "tb", "-o", "tb.out",
           "-Ptb.ULTRA_SCALE=%d" % us, "-Ptb.BACKPRESSURE=%d" % bp, "-Ptb.NIN=%d" % nin,
           "-Ptb.PERIOD=%d" % ratio, "-Ptb.IMODE=%d" % imode, "-Ptb.OMODE=%d" % omode,
           "-Ptb.DRAIN=%d" % drain, "-Ptb.TIMEOUT=%d" % (nin * ratio * 6 + 100000), "tb.v"] + srcs
    r = subprocess.run(cmd, cwd=d, capture_output=True, text=True)
    if r.returncode != 0:
        return name, mode, us, "BUILD FAILED: " + (r.stderr or r.stdout)[-600:]
    r = subprocess.run(["vvp", "-n", "tb.out"], cwd=d, capture_output=True, text=True)
    res = [l for l in r.stdout.splitlines() if l.startswith("RESULT")]
    if not res:
        return name, mode, us, "SIM FAILED: " + (r.stdout + r.stderr)[-600:]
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
    for fn, data in (("pad.hex", hexs), ("cmp.hex", hexs), ("samples.hex", shex), ("tb.v", TB)):
        with open(os.path.join(d, fn), "w") as f:
            f.write(data)
    bp, imode, omode = MODES[mode]
    cmd = ["iverilog", "-g2012", "-DSYM", "-s", "tb", "-o", "tb.out",
           "-Ptb.ULTRA_SCALE=%d" % us, "-Ptb.BACKPRESSURE=%d" % bp, "-Ptb.NIN=%d" % nin,
           "-Ptb.PERIOD=%d" % ratio, "-Ptb.IMODE=%d" % imode, "-Ptb.OMODE=%d" % omode,
           "-Ptb.DRAIN=4000", "-Ptb.TIMEOUT=%d" % (nin * ratio * 8 + 100000), "tb.v"] + srcs
    r = subprocess.run(cmd, cwd=d, capture_output=True, text=True)
    if r.returncode != 0:
        return name, mode, us, "BUILD FAILED: " + (r.stderr or r.stdout)[-600:]
    r = subprocess.run(["vvp", "-n", "tb.out"], cwd=d, capture_output=True, text=True)
    res = [l for l in r.stdout.splitlines() if l.startswith("RESULT")]
    if not res:
        return name, mode, us, "SIM FAILED: " + (r.stdout + r.stderr)[-600:]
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
    ap.add_argument("-j", type=int, default=os.cpu_count())
    args = ap.parse_args()
    rtl = os.path.expanduser(args.rtl)
    srcs = [os.path.join(rtl, f) for f in RTL_FILES]
    missing = [f for f in srcs if not os.path.isfile(f)]
    if missing or not shutil.which("iverilog"):
        sys.exit("iverilog or RTL files missing: %s" % ", ".join(missing))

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
    fails = 0
    with concurrent.futures.ThreadPoolExecutor(max_workers=args.j) as ex:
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
