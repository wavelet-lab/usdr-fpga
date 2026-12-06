#!/usr/bin/env python3
"""firc - FIR microcode compiler for the reconfigurable DSP-tile filter chain.

Examples
    firc.py --list
    firc.py -c i128x -o prog.bin
    firc.py -c 8x --ratio 2 --c fir_8x.h --verilog fir_8x.vh -v
    firc.py --chain dec3_1,dec2_59 --fin 100e6 --fdsp 400e6 --family 7series --listing -
    firc.py -c 5x --addr-ad-width 6 --no-encode --stream raw.bin
    firc.py --c-lib fir_std --grade std,rej --family 7series

See doc/firc.md.
"""
import argparse
import logging
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

from fircomp import Backend, FirError, Target, compile_chain, load_library  # noqa: E402
from fircomp.cgen import generate as generate_c_lib, parse_grades  # noqa: E402

DEFAULT_FILTERS = os.path.join(HERE, "fir_filters.py")
log = logging.getLogger("firc")


def parse_args(argv):
    p = argparse.ArgumentParser(prog="firc.py", formatter_class=argparse.RawDescriptionHelpFormatter,
                                description=__doc__.split("\n\n")[0],
                                epilog="Output FILE may be '-' for stdout. Without any output option the chain is "
                                       "compiled and only the summary is printed.")
    g = p.add_argument_group("filter selection")
    g.add_argument("-f", "--filters", metavar="FILE", default=DEFAULT_FILTERS,
                   help="filter data file (default: %(default)s)")
    g.add_argument("-c", "--config", metavar="NAME", help="configuration from the CONFIGS table of the data file")
    g.add_argument("--chain", metavar="F1,F2,..", help="ad-hoc chain of filter names, first stage first ('' = bypass)")
    g.add_argument("-l", "--list", action="store_true", help="list the filters and configurations of the data file")

    g = p.add_argument_group("rates")
    g.add_argument("--fdsp", type=float, default=1000e6, metavar="HZ", help="tile clock (default: %(default)g)")
    g.add_argument("--fin", type=float, metavar="HZ", help="input sample rate")
    g.add_argument("--ratio", type=float, metavar="R",
                   help="fdsp / fin, alternative to --fin (default: the ratio of the configuration)")

    g = p.add_argument_group("target (defaults may be overridden by TARGET in the data file)")
    g.add_argument("--stages", type=int, metavar="N", help="number of DSP tiles (default: 8)")
    g.add_argument("--depth", type=int, metavar="N", help="instructions per tile (default: 32)")
    g.add_argument("--b-width", type=int, metavar="BITS", help="coefficient width (default: 18)")
    g.add_argument("--addr-ad-width", type=int, metavar="BITS", help="A/D delay line address width (default: 5)")
    g.add_argument("--addr-c-width", type=int, metavar="BITS", help="C delay line address width (default: 4)")
    g.add_argument("--family", choices=("us", "7series"), help="DSP family (default: us)")
    g.add_argument("--rounding", dest="rounding", action="store_true", default=None,
                   help="round half up at the output, needs ROUNDING=1 RTL (default)")
    g.add_argument("--no-rounding", dest="rounding", action="store_false", help="truncate at the output")

    g.add_argument("--pad-idle", action="store_true",
                   help="interpolators: pad the schedule with do-nothing rows up to the clock budget "
                        "(for RTL without working backpressure)")

    g = p.add_argument_group("output")
    g.add_argument("-o", "--bin", metavar="FILE", help="microcode image, row-major binary (prog.bin format)")
    g.add_argument("--stream", metavar="FILE", help="bit-serial configuration stream, binary")
    g.add_argument("--c", dest="c_out", metavar="FILE", help="configuration stream as a C array")
    g.add_argument("--verilog", metavar="FILE", help="configuration stream as a Verilog vector")
    g.add_argument("--ucode-verilog", metavar="FILE", help="microcode image as a Verilog concatenation")
    g.add_argument("--listing", metavar="FILE", help="program listing")
    g.add_argument("--no-encode", dest="encode", action="store_false",
                   help="do not RLE-compress the configuration stream (--stream, --c, --verilog)")
    g.add_argument("--name", metavar="SYM", help="C / Verilog symbol (default: comp_fir_data, or orig_fir_data with --no-encode)")

    g = p.add_argument_group("C library of all configurations")
    g.add_argument("--c-lib", metavar="BASE",
                   help="write BASE.h and BASE.c with every configuration of the grades given by --grade: "
                        "tables of the supported decimation and interpolation ratios and the RLE-compressed "
                        "configuration stream of each (symbol prefix: --name, default firc). The pair is data only "
                        "and is used with firc_generic.h / firc_generic.c")
    g.add_argument("--grade", metavar="G1[,G2..]", default="std",
                   help="grades for --c-lib: std, rej, flat. One entry per ratio; where several grades have "
                        "the ratio the one listed first is taken (default: %(default)s)")

    g = p.add_argument_group("diagnostics")
    g.add_argument("-v", "--verbose", action="count", default=0,
                   help="-v: stages and schedule grids, -vv: also the listing and scheduler debug")
    g.add_argument("-q", "--quiet", action="store_true", help="errors only")
    return p.parse_args(argv)


def make_target(args, lib):
    kw = dict(lib.target)
    for opt, key in (("stages", "stages"), ("depth", "cmd_depth"), ("b_width", "b_width"),
                     ("addr_ad_width", "addr_ad_width"), ("addr_c_width", "addr_c_width"), ("rounding", "rounding")):
        v = getattr(args, opt)
        if v is not None:
            kw[key] = v
    if args.family is not None:
        kw["ultrascale"] = args.family == "us"
    try:
        return Target(**kw)
    except TypeError as e:
        raise FirError("bad TARGET in %s: %s" % (lib.path, e)) from None


def list_library(lib, out):
    out.write("Filters (%s):\n" % lib.path)
    for s in lib.filters.values():
        out.write("  %-10s %-9s %s%-3d %3d taps %3d products  %s\n" %
                  (s.name, s.kind, "x" if s.is_interp else "/", s.ratio, s.length(), s.mul_count(), s.doc))
    out.write("\nConfigurations:\n")
    for c in lib.configs.values():
        out.write("  %-8s %-7s %-4s fdsp/fin=%-5g %s%s\n" %
                  (c.name, c.rate_change(), c.grade or "-", c.ratio, " -> ".join(s.name for s in c.chain) or "(bypass)",
                   "   # " + c.doc if c.doc else ""))


# one-line key of Backend.listing(), using the flag letters of the grid
LISTING_KEY = "row: operation    [A],  [D],  [C],      B, (L     c    )msk, <:!, > ;; word   " \
              "(A/D/C delay addresses, B constant; flags as in the grid)\n"


def write_out(path, data):
    """Write str or bytes to a file or to stdout ('-')."""
    if path == "-":
        if isinstance(data, bytes):
            sys.stdout.flush()
            sys.stdout.buffer.write(data)
            sys.stdout.buffer.flush()
        else:
            sys.stdout.write(data if data.endswith("\n") else data + "\n")
        return
    with open(path, "wb" if isinstance(data, bytes) else "w") as f:
        f.write(data if isinstance(data, bytes) or data.endswith("\n") else data + "\n")
    log.info("wrote %s", path)


def write_c_lib(args, lib):
    if args.config is not None or args.chain is not None:
        raise FirError("--c-lib takes every configuration of the data file: do not give --config or --chain")
    if args.fin is not None or args.ratio is not None:
        raise FirError("--c-lib compiles every configuration at its own ratio: do not give --fin or --ratio")
    if args.c_lib == "-":
        raise FirError("--c-lib writes two files: give a file name without extension")
    base = args.c_lib[:-2] if args.c_lib.endswith((".h", ".c")) else args.c_lib
    target = make_target(args, lib)
    grades = parse_grades(args.grade)
    log.info("target: %s", target.describe())
    h, c, entries, skipped = generate_c_lib(lib, target, grades, base, args.name or "firc", args.fdsp, args.pad_idle)
    write_out(base + ".h", h)
    write_out(base + ".c", c)
    for cfg, why in skipped:
        log.info("left out %s (%s): %s", cfg.name, cfg.grade or "-", why)
    if not args.quiet:
        ndec = sum(1 for cfg, _, _ in entries if cfg.decim > 1)
        nint = sum(1 for cfg, _, _ in entries if cfg.interp > 1)
        sys.stderr.write("%s.h, %s.c: grades %s, %s, %d decimators, %d interpolators, %d bytes of filter data%s\n" % (
            base, base, ",".join(grades), target.family, ndec, nint, sum(len(st) for _, _, st in entries),
            ", %d configurations left out (-v lists them)" % len(skipped) if skipped else ""))
    return 0


def main(argv=None):
    args = parse_args(sys.argv[1:] if argv is None else argv)
    level = logging.ERROR if args.quiet else (logging.WARNING, logging.INFO, logging.DEBUG)[min(args.verbose, 2)]
    logging.basicConfig(level=level, format="%(message)s", stream=sys.stderr)

    try:
        lib = load_library(args.filters)
        if args.list:
            list_library(lib, sys.stdout)
            return 0
        if args.c_lib is not None:
            return write_c_lib(args, lib)
        if (args.config is None) == (args.chain is None):
            raise FirError("give one of --config or --chain (or --list, --c-lib)")
        if args.config is not None:
            cfg = lib.config(args.config)
        else:
            cfg = lib.chain([n.strip() for n in args.chain.split(",") if n.strip()])
        if args.fin is not None and args.ratio is not None:
            raise FirError("give only one of --fin and --ratio")

        target = make_target(args, lib)
        fdsp = args.fdsp
        fin = args.fin if args.fin is not None else fdsp / (args.ratio if args.ratio is not None else cfg.ratio)

        log.info("target: %s", target.describe())
        log.info("config %s (%s): fdsp %.6g MHz, fin %.6g MHz", cfg.name, cfg.rate_change(), fdsp / 1e6, fin / 1e6)
        prog = compile_chain(cfg.chain, target, fdsp, fin, pad_idle=args.pad_idle)
        be = Backend(target)
        image = be.image(prog)      # encodes every instruction: all range checks happen here at the latest

        if args.verbose >= 1:
            log.info("grid: < consume input, L load A/D, c load C, > bypass to next tile, ! produce output; "
                     "P accumulator, I PCIN, R rounding")
            for i, lay in enumerate(prog.layouts):
                log.info("GROUP%d %s: %s\n%s", i, lay.stage.name if lay.stage else "forward", lay.describe(), lay.grid())
        if args.verbose >= 2:
            log.debug("%s", LISTING_KEY + be.listing(prog))

        name = args.name or ("comp_fir_data" if args.encode else "orig_fir_data")
        stream = None
        if args.stream or args.c_out or args.verilog:
            stream = be.config_stream(prog, args.encode)
        if args.bin:
            write_out(args.bin, image)
        if args.stream:
            write_out(args.stream, bytes(stream))
        if args.c_out:
            write_out(args.c_out, be.emit_c(stream, name))
        if args.verilog:
            write_out(args.verilog, be.emit_verilog(stream, name))
        if args.ucode_verilog:
            write_out(args.ucode_verilog, be.emit_verilog_ucode(prog, args.name or "ucode_dat"))
        if args.listing:
            write_out(args.listing, LISTING_KEY + be.listing(prog))

        if not args.quiet:
            summary = "%s: %s, %d of %d tiles [%s], fin %.6g MHz -> fout %.6g MHz, image %d bytes" % (
                cfg.name, cfg.rate_change(), prog.used_tiles, target.stages,
                ", ".join("%s %s" % (l.stage.name, l.describe()) for l in prog.layouts if l.stage),
                fin / 1e6, prog.fout / 1e6, len(image))
            if stream is not None:
                summary += ", stream %d bytes%s" % (len(stream), " (RLE)" if args.encode else "")
            sys.stderr.write(summary + "\n")
        return 0
    except FirError as e:
        sys.stderr.write("firc: error: %s\n" % e)
        return 1


if __name__ == "__main__":
    sys.exit(main())
