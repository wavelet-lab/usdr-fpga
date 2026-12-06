#!/usr/bin/env python3
"""|S21| of filter chains from the firc filter data file (../fir_filters.py).

What to plot is chosen on the command line, in this order:
    -c NAMES         configurations of the data file (CONFIGS)
    -s NAMES         single filters (FILTERS), each plotted as a one-stage chain
    --chain F1,F2..  an ad-hoc chain of filters, first stage first (may be repeated)
If none of these is given, the plots are picked from the data file: --select says whether
configurations or single filters are taken, --type and --kind narrow them down. With no
selection options at all the x12, x24, x48 and x96 interpolators are plotted.
-n N keeps the first N of whatever was selected.

Examples
    plot_s21_int.py out.png                              x12 / x24 / x48 / x96 interpolators
    plot_s21_int.py -c i4x,i8x,i16x out.png              three configurations
    plot_s21_int.py --type dec -n 6 out.png              the first six decimator configurations
    plot_s21_int.py --select filters --kind halfband --type int out.png
    plot_s21_int.py -s int3_81,int3_47 --chain int3_59,int2_1 --fp 0.35 out.png
    plot_s21_int.py --list                               what the data file holds

The frequency axis is in units of the low sample rate of the chain: the input rate of an
interpolator, the output rate of a decimator. The bands k +- fp around its multiples are
then the images (interpolator) or the bands that alias onto the passband (decimator).
"""
import argparse
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, ".."))

from fircomp import FirError, load_library  # noqa: E402
from fircomp.filters import KINDS, NYQUIST  # noqa: E402

DEFAULT_FILTERS = os.path.join(HERE, "..", "fir_filters.py")
DEFAULT_CONFIGS = ["i12x", "i24x", "i48x", "i96x"]
UNITY = 131072.0                                    # B value of gain 1 (tile output is P >> 17)
COL = ['#1f7ae0', '#f26b38', '#f2a900', '#00b894', '#8e5bd6', '#d6336c', '#5c7080', '#7a9e1f']
LS = ['-', '--', '-.', ':']
GREY = '#9a9a9a'; INK = '#1a1a1a'; MUTE = '#666666'


class Chain:
    """One curve of the figure: stages, direction and the rate of every stage."""

    def __init__(self, name, stages):
        if not stages:
            raise FirError("%s: empty chain, nothing to plot" % name)
        if any(s.is_interp for s in stages) and not all(s.is_interp for s in stages):
            raise FirError("%s: a chain that both decimates and interpolates is not supported" % name)
        self.name = name
        self.stages = stages
        self.interp = stages[0].is_interp
        self.n = int(np.prod([s.ratio for s in stages]))       # total rate change
        # (impulse response, sample rate of the taps in units of the low rate) per stage
        self.taps = []
        rate = 1.0 if self.interp else float(self.n)
        for s in stages:
            # an L-th band interpolator is stored at half scale, the tile doubles its products
            h = np.array(s.impulse(), dtype=float) * (2.0 if s.kind == NYQUIST else 1.0)
            if self.interp:
                rate *= s.ratio
            self.taps.append((h, rate, s.ratio if self.interp else 1))
            if not self.interp:
                rate /= s.ratio

    @property
    def label(self):
        return "%s  %s%d" % (self.name, "×" if self.interp else "/", self.n)

    @property
    def desc(self):
        names = [s.name for s in self.stages]
        out, i = [], 0
        while i < len(names):                                  # fold repeats: int2_2 ×3
            j = i
            while j < len(names) and names[j] == names[i]:
                j += 1
            out.append(names[i] + (" ×%d" % (j - i) if j - i > 1 else ""))
            i = j
        return " → ".join(out)

    def response(self, f):
        """(whole chain, first stage alone, DC gain); responses are normalised to DC = 1."""
        tot = np.ones(len(f)); first = None; dc = 1.0
        for h, rate, gain in self.taps:
            n = np.arange(len(h)) - (len(h) - 1) / 2
            H = np.zeros(len(f))
            for a in range(0, len(f), 20000):                  # zero-phase (symmetric taps): real response
                H[a:a + 20000] = np.cos(2 * np.pi * np.outer(f[a:a + 20000] / rate, n)) @ h
            s = H / h.sum()
            tot = tot * s
            dc *= h.sum() / (gain * UNITY)
            if first is None:
                first = s
        return tot, first, dc


def names_of(values):
    return [n for v in values or [] for n in v.split(",") if n]


def select(lib, args):
    """The list of Chain objects asked for on the command line."""
    chains = [Chain(n, lib.config(n).chain) for n in names_of(args.config)]
    chains += [Chain(n, [lib.stage(n)]) for n in names_of(args.filter)]
    chains += [Chain("+".join(names_of([c])), [lib.stage(n) for n in names_of([c])]) for c in args.chain or []]
    if not chains:
        if args.select is None and args.type is None and args.kind is None:
            chains = [Chain(n, lib.config(n).chain) for n in DEFAULT_CONFIGS]
        else:
            if args.select == "filters":
                pool = [(s.name, [s]) for s in lib.filters.values()]
            else:
                pool = [(c.name, c.chain) for c in lib.configs.values() if c.chain]
            for name, stages in pool:
                if any(s.is_interp for s in stages) and not all(s.is_interp for s in stages):
                    continue
                if args.type and (args.type == "int") != stages[0].is_interp:
                    continue
                if args.kind and not any(s.kind == args.kind for s in stages):
                    continue
                chains.append(Chain(name, stages))
    if args.num is not None:
        chains = chains[:args.num]
    if not chains:
        raise FirError("nothing selected (use --list)")
    return chains


def list_library(lib):
    print("filters (-s):")
    for s in lib.filters.values():
        print("  %-10s %-9s %s%-3d %3d taps  %s" % (s.name, s.kind, "x" if s.is_interp else "/", s.ratio, s.length(), s.doc))
    print("configurations (-c):")
    for c in lib.configs.values():
        if c.chain:
            print("  %-8s %-9s %s" % (c.name, c.rate_change(), ", ".join(s.name for s in c.chain)))


def parse_args(argv):
    p = argparse.ArgumentParser(description=__doc__.split("\n\n")[0], epilog=__doc__.split("\n\n", 1)[1],
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("out", nargs="?", metavar="OUT.png", help="image file to write")
    p.add_argument("-f", "--filters", metavar="FILE", default=DEFAULT_FILTERS, help="filter data file (default: ../fir_filters.py)")
    p.add_argument("-l", "--list", action="store_true", help="list the filters and configurations and exit")
    g = p.add_argument_group("what to plot")
    g.add_argument("-c", "--config", action="append", metavar="NAMES", help="configurations, comma separated")
    g.add_argument("-s", "--filter", action="append", metavar="NAMES", help="single filters, comma separated")
    g.add_argument("--chain", action="append", metavar="F1,F2,..", help="ad-hoc chain of filters, first stage first")
    g.add_argument("--select", choices=("configs", "filters"),
                   help="without -c / -s / --chain: take configurations (default) or single filters from the data file")
    g.add_argument("--type", choices=("int", "dec"), help="with --select: interpolators or decimators only")
    g.add_argument("--kind", choices=KINDS, help="with --select: only chains that have a stage of this kind")
    g.add_argument("-n", "--num", type=int, metavar="N", help="plot at most N chains, the first N selected")
    g = p.add_argument_group("figure")
    g.add_argument("--fp", type=float, default=0.4, metavar="F",
                   help="passband edge in units of the low sample rate (default: %(default)s)")
    g.add_argument("--title", help="figure title")
    g.add_argument("--dpi", type=int, default=100)
    args = p.parse_args(argv)
    if not args.list and not args.out:
        p.error("give the output file OUT.png (or --list)")
    if not 0 < args.fp < 0.5:
        p.error("--fp must be between 0 and 0.5")
    if args.num is not None and args.num < 1:
        p.error("-n must be at least 1")
    return args


db = lambda v: 20 * np.log10(np.maximum(np.abs(v), 1e-9))


def plot(chains, args):
    import matplotlib; matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    FP = args.fp
    plt.rcParams.update({'font.size': 10, 'axes.edgecolor': '#bbbbbb', 'axes.labelcolor': MUTE, 'xtick.color': MUTE,
                         'ytick.color': MUTE, 'axes.spines.top': False, 'axes.spines.right': False})
    nc = len(chains)
    height = max(3.4 * nc, 7.5)
    head = 1.7 / height                                        # title block, fixed size in inches
    fig = plt.figure(figsize=(19.5, height), facecolor='white')
    gs = fig.add_gridspec(2 * nc, 2, width_ratios=[1.55, 1], left=0.055, right=0.985, top=1 - head, bottom=0.8 / height,
                          hspace=1.3 if nc > 1 else 0.6, wspace=0.16)
    style = lambda i: dict(color=COL[i % len(COL)], ls=LS[(i // len(COL) + i) % len(LS)] if nc > 1 else '-')
    res = []
    for i, ch in enumerate(chains):
        N = ch.n
        ppu = int(max(100, min(3000, 600000 // max(N // 2, 1))))    # points per unit of the low rate
        f = np.linspace(0, N / 2, int(N / 2 * ppu) + 1)
        tot, first, dc = ch.response(f)
        img = np.zeros(len(f), bool)
        for k in range(1, N // 2 + 1): img |= (f >= k - FP) & (f <= k + FP)
        worst = db(tot[img]).max(); fw = f[img][np.argmax(db(tot[img]))]
        pb = db(tot[f <= FP]); res.append((ch.label, worst, fw, pb.min(), pb.max(), dc))
        ax = fig.add_subplot(gs[2 * i:2 * i + 2, 0])
        ax.axvspan(0.02, FP, color='#f1f1f1', lw=0)
        if len(ch.stages) > 1:
            ax.plot(f[1:], db(first[1:]), color=GREY, lw=1.2, label='first stage alone (%s)' % ch.stages[0].name)
        ax.plot(f[1:], db(tot[1:]), color=COL[i % len(COL)], lw=1.6, label='whole chain')
        ax.set_xscale('log'); ax.set_xlim(0.02, N / 2); ax.set_ylim(-170, 8); ax.set_yticks(range(-160, 1, 40))
        ax.grid(True, which='major', color='#e4e4e4', lw=0.8); ax.set_axisbelow(True)
        ax.set_ylabel('|S21|, dB')
        ax.set_title('%s   %s' % (ch.label, ch.desc), loc='left', fontweight='bold', color=INK, fontsize=11.5)
        ax.legend(loc='lower left', ncol=2, frameon=False, fontsize=9.5)
        ax.text(0.995, 0.06, 'worst %s of ±%g f_low: %.1f dB (at %.2f f_low)' % ('image' if ch.interp else 'alias', FP, worst, fw),
                transform=ax.transAxes, ha='right', va='bottom', color=MUTE, fontsize=10,
                bbox=dict(fc='white', ec='none', alpha=0.8, pad=1.5))
        if i == nc - 1:
            ax.set_xlabel('frequency / low sample rate f_low  (log scale; right edge = Nyquist of the high rate; '
                          'shaded = passband 0…%g)' % FP)

    fz = np.linspace(0, 1.0, 4001)
    ax = fig.add_subplot(gs[0:nc, 1]); ax.axvspan(0, FP, color='#f1f1f1', lw=0); ax.axvspan(1 - FP, 1.0, color='#fbeeee', lw=0)
    for i, ch in enumerate(chains):
        ax.plot(fz, db(ch.response(fz)[0]), lw=2.2, label=ch.label, **style(i))
    ax.axvline(0.5, color='#b0b0b0', lw=1.2)
    tr = ax.get_xaxis_transform()                              # x in data, y in axes fraction
    ax.text(0.495, 0.86, 'Nyquist of f_low', ha='right', va='top', color=MUTE, fontsize=9.5, transform=tr)
    ax.text(1 - FP / 2, 0.86, 'first image / alias band\n%g…%g f_low' % (1 - FP, 1 + FP), ha='center', va='top',
            color=MUTE, fontsize=9.5, transform=tr)
    ax.set_xlim(0, 1.0); ax.set_ylim(-110, 5); ax.grid(True, color='#e4e4e4', lw=0.8); ax.set_axisbelow(True)
    ax.set_ylabel('|S21|, dB')
    ax.set_title('Zoom: passband, transition and first image / alias band, 0…1 f_low', loc='left', fontweight='bold', color=INK, fontsize=11.5)
    ax.legend(loc='lower left', frameon=False, ncol=1 + nc // 9)

    fr = np.linspace(0, FP, 2001)
    ax = fig.add_subplot(gs[nc:2 * nc, 1]); ax.set_facecolor('#f1f1f1')
    for i, ch in enumerate(chains):
        ax.plot(fr, 1000 * db(ch.response(fr)[0]), lw=2.2, label=ch.label, **style(i))
    ax.set_xlim(0, FP); ax.grid(True, color='#dddddd', lw=0.8); ax.set_axisbelow(True)
    ax.set_ylabel('|S21|, millidB'); ax.set_xlabel('frequency / low sample rate f_low')
    ax.set_title('Zoom: passband 0…%g f_low, ripple' % FP, loc='left', fontweight='bold', color=INK, fontsize=11.5)
    ax.legend(loc='lower left', frameon=False, ncol=1 + nc // 9)

    kinds = {ch.interp for ch in chains}
    what = 'interpolators' if kinds == {True} else 'decimators' if kinds == {False} else 'interpolators and decimators'
    title = args.title or 'reconf_dsp_fir %s: |S21| of the coefficient chains' % what
    fig.text(0.055, 1 - 0.35 * head, title, fontsize=16.5, fontweight='bold', color=INK, va='center')
    fig.text(0.055, 1 - 0.68 * head, 'Computed from the integer coefficients (ideal arithmetic, no rounding); DC normalised to 0 dB. '
             'f_low = input rate of an interpolator, output rate of a decimator.', fontsize=10.5, color=MUTE, va='center')
    fig.savefig(args.out, dpi=args.dpi)
    for r in res:
        print('%-16s worst image/alias %6.1f dB at %.3f f_low, passband %+.4f..%+.4f dB, DC gain %.6f' % r)


def main(argv=None):
    args = parse_args(argv)
    try:
        lib = load_library(args.filters)
        if args.list:
            list_library(lib)
            return 0
        plot(select(lib, args), args)
    except FirError as e:
        sys.stderr.write("plot_s21_int: error: %s\n" % e)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
