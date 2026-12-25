"""Universal layout: schedules one filter stage on a grid of DSP tiles.

A Layout is a grid, `columns` (tiles) by `rows` (instructions executed in a loop). Building one is

    budget    rows the stage may use: tile clocks per input sample (interpolator) or per
              output sample (decimator)
    plan      a planner picks the strategy and the grid size from the budget and the target
    place     the strategy fills the cells through the Layout primitives op / load / produce /
              bypass, which keep track of delay-line addresses and check the target limits

doc/firc.md describes every strategy in detail; the class docstrings here are the short form.
"""
import itertools
import logging
import math

from .filters import HALFBAND, SYMMETRIC, NYQUIST, POLYPHASE
from .ir import Instr, Op, LOAD_A, LOAD_D, LOAD_C
from .target import AddressError, LayoutError

log = logging.getLogger("firc")


class Column:
    """Program of one tile under construction."""

    def __init__(self, depth):
        self.cells = [Instr() for _ in range(depth)]
        # samples loaded into each delay line since row 0: later rows see every older sample
        # one address further away
        self.adv_a = 0
        self.adv_d = 0
        self.adv_c = 0

    def __getitem__(self, row):
        return self.cells[row]

    def __len__(self):
        return len(self.cells)


class Layout:
    """Schedule of one stage (or of the forwarding filler) on `ccount` tiles."""

    def __init__(self, target, stage=None, fdsp=None, fin=None, pad_idle=False):
        self.target = target
        self.stage = stage
        self.fdsp = fdsp
        self.fin = fin
        # legacy interpolator schedules: stretch the program over the whole clock budget with
        # do-nothing rows instead of letting the tile wait for its next input sample
        self.pad_idle = pad_idle
        self.budget = 0
        self.strategy = None
        self.columns = []
        self.rows = 0

    # ------------------------------------------------------------------ construction
    @classmethod
    def schedule(cls, stage, target, fdsp, fin, pad_idle=False):
        """Schedule `stage` running from input rate `fin` on tiles clocked at `fdsp`."""
        lay = cls(target, stage, fdsp, fin, pad_idle)
        if stage.is_interp:
            lay.budget = math.floor(fdsp / fin)
        else:
            lay.budget = math.floor(fdsp * stage.ratio / fin)
        if lay.budget < 1:
            raise LayoutError("%s: input rate %.6g MHz is too high for the tile clock %.6g MHz" %
                              (stage.name, fin / 1e6, fdsp / 1e6))
        planner = PLANNERS.get((stage.kind, stage.is_interp))
        if planner is None:
            raise LayoutError("%s: no layout strategy for a %s %s" %
                              (stage.name, stage.kind, "interpolator" if stage.is_interp else "decimator"))
        lay.strategy = planner(lay)
        lay.allocate(lay.strategy.cols, lay.strategy.rows)
        try:
            lay.strategy.place(lay)
        except AddressError:
            # longer than the delay lines in the regular layout: a symmetric decimator can
            # still fit when its tiles load only the input phases they need
            if stage.kind != SYMMETRIC or stage.is_interp:
                raise
            lay.strategy = plan_step_decimator(lay)
            lay.allocate(lay.strategy.cols, lay.strategy.rows)
            lay.strategy.place(lay)
        return lay

    @classmethod
    def forward(cls, target, count):
        """Filler for the unused tiles at the end of the row."""
        lay = cls(target)
        lay.strategy = Forward(count)
        lay.allocate(count, 1)
        lay.strategy.place(lay)
        return lay

    def allocate(self, cols, rows):
        name = self.stage.name if self.stage else "forward"
        if rows < 1 or cols < 1:
            raise LayoutError("%s: empty schedule (%d columns x %d rows)" % (name, cols, rows))
        if rows > self.target.cmd_depth:
            raise LayoutError("%s: schedule needs %d rows, a tile holds %d instructions" %
                              (name, rows, self.target.cmd_depth))
        self.rows = rows
        self.columns = [Column(self.target.cmd_depth) for _ in range(cols)]

    # ------------------------------------------------------------------ properties
    @property
    def ccount(self):
        return len(self.columns)

    @property
    def rows_max(self):
        """Rows the stage may use: the clock budget, limited by the tile program depth."""
        return min(self.budget, self.target.cmd_depth)

    def rnd_op(self):
        """Opcode of the first product of an output sample."""
        return Op.RADpBx if self.target.rounding else Op.ADpBx

    def describe(self):
        return "%s %d col x %d rows" % (self.strategy.name, self.ccount, self.rows)

    # ------------------------------------------------------------------ cell primitives
    def op(self, col, row, op, b=0, a=0, d=0, c=None, relative=True):
        """Place a DSP operation. With `relative` the addresses are delays at row 0 and are
        corrected for the samples loaded since; otherwise they are written as given."""
        t = self.target
        column = self.columns[col]
        ins = column[row]
        b = int(b)
        if b < t.b_min or b > t.b_max:
            raise LayoutError("%s: coefficient %d does not fit B [%d; %d]" % (self._name(), b, t.b_min, t.b_max))
        if op == Op.IPADpBxpp and not t.ultrascale:
            raise LayoutError("%s: OP_IPADpBxpp needs an UltraScale target" % self._name())
        if relative:
            a += column.adv_a
            d += column.adv_d
            if c is not None:
                c += column.adv_c
        c = c or 0
        if not (0 <= a < t.ad_depth and 0 <= d < t.ad_depth and 0 <= c < t.c_depth):
            raise AddressError("%s: delay-line address out of range, a=%d d=%d (max %d), c=%d (max %d); "
                               "the filter is too long for the delay lines" %
                              (self._name(), a, d, t.ad_depth - 1, c, t.c_depth - 1))
        ins.op = op
        ins.b = b
        ins.a = a
        ins.d = d
        ins.c = c
        ins.valid = 1

    def load(self, col, row, a=False, d=False, c=False, advance=True):
        """Consume one input sample in this cell and shift it into the selected delay lines."""
        column = self.columns[col]
        ins = column[row]
        if advance:
            column.adv_a += 1 if a else 0
            column.adv_d += 1 if d else 0
            column.adv_c += 1 if c else 0
        ins.load = (LOAD_A if a else 0) | (LOAD_D if d else 0) | (LOAD_C if c else 0)
        ins.consume = 1
        ins.valid = 1

    def produce(self, col, row):
        """The result of this cell is an output sample of the stage."""
        self.columns[col][row].produce = 1

    def bypass(self, col, row):
        """The tile passes its input stream on to the next tile (all columns of a stage
        work on the same samples); only the last column outputs results."""
        ins = self.columns[col][row]
        ins.bypass = 1
        ins.valid = 1

    def _name(self):
        return self.stage.name if self.stage else "forward"

    # ------------------------------------------------------------------ reporting
    def grid(self):
        """Schedule as text, one line per row, one field per column."""
        rows = max(self.rows, 1)
        cells = [[self.columns[c][r].short() for c in range(self.ccount)] for r in range(rows)]
        width = [max(len(cells[r][c]) for r in range(rows)) for c in range(self.ccount)]
        width = [max(w, 5) for w in width]
        out = ["    row | " + " | ".join(("col%d" % c).ljust(width[c]) for c in range(self.ccount))]
        for r in range(rows):
            out.append("    %3d | " % r + " | ".join(cells[r][c].ljust(width[c]) for c in range(self.ccount)))
        return "\n".join(out)


# ====================================================================== strategies

class Strategy:
    """A way to spread the products of one stage over a grid. `cols` and `rows` are fixed by
    the planner, `place` fills the Layout."""
    name = "?"

    def __init__(self, cols, rows):
        self.cols = cols
        self.rows = rows

    def place(self, lay):
        raise NotImplementedError


def _idle(lay, col, row):
    """Cell without a product that keeps the sum chain alive: P = PCIN."""
    lay.op(col, row, Op.IADpBxp, relative=False)


def _pip(lay, col, row):
    """P = P + PCIN: collect the sum of the tile to the left."""
    lay.op(col, row, Op.PIp, relative=False)


class Forward(Strategy):
    """Unused tiles: one instruction that moves every sample from input to output."""
    name = "FWD"

    def __init__(self, cols):
        super().__init__(cols, 1)

    def place(self, lay):
        for col in range(self.cols):
            lay.bypass(col, 0)
            lay.load(col, 0)
            lay.produce(col, 0)


# ---------------------------------------------------------------------- decimators

class DecimStrategy(Strategy):
    """Common frame of the decimator layouts.

    Products are dealt row by row, left to right. The stage consumes `n` input samples per
    period, one every rows // n rows starting at row 0. A half-band puts the first of its two
    samples into the C line of column 0 (the centre-tap branch) and the second into A/D (the
    filtered branch); other filters load every sample into A and D. The first product of a
    period carries the rounding: through C for a half-band (the centre sample is added there),
    with OP_RADpBx otherwise. The last column produces the output in the last row.
    """
    sum_column = False      # the last column holds no products

    def place(self, lay):
        st = lay.stage
        cols, rows, n = self.cols, self.rows, st.ratio
        step = rows // n
        if step < 1:
            raise LayoutError("%s: %d rows cannot take in %d samples per period; lower the input rate" %
                              (st.name, rows, n))
        taps = st.pair_taps()
        idx = 0
        for row in range(rows):
            for col in range(cols):
                summing = self.sum_column and col == cols - 1
                if summing:
                    self.sum_cell(lay, col, row)
                elif idx < len(taps):
                    b, a, d = taps[idx]
                    if col == 0 and row == 0:
                        if st.is_halfband:
                            lay.op(col, row, Op.CADpBxp, b, a, d, c=(a + d) // 2)
                        else:
                            lay.op(col, row, lay.rnd_op(), b, a, d)
                    else:
                        lay.op(col, row, self.tap_op(lay, col, row), b, a, d)
                    idx += 1
                else:
                    self.idle_cell(lay, col, row)

                if row % step == 0 and row // step < n:
                    if summing:
                        lay.load(col, row)
                    elif row == 0 and st.is_halfband:
                        lay.load(col, row, c=(col == 0))
                    else:
                        lay.load(col, row, a=True, d=True)

                if col < cols - 1:
                    lay.bypass(col, row)
                elif row == rows - 1:
                    lay.produce(col, row)
        if idx != len(taps):
            raise LayoutError("%s: internal error, placed %d of %d products" % (st.name, idx, len(taps)))

    def tap_op(self, lay, col, row):
        raise NotImplementedError

    def idle_cell(self, lay, col, row):
        _idle(lay, col, row)

    def sum_cell(self, lay, col, row):
        raise NotImplementedError


class DecimSCOL(DecimStrategy):
    """Single column: a plain MAC, one product per row accumulated in P."""
    name = "SCOL"

    def tap_op(self, lay, col, row):
        return Op.PADpBxp


class DecimHSUM(DecimStrategy):
    """Horizontal sum: every column accumulates its own products in P, the last row adds the
    columns together along the PCIN chain.

    UltraScale folds that addition into the last product row (OP_IPADpBxpp). 7-series cannot
    add P, PCIN and a product at once, so the last row must be free of products in columns
    1..: either the products leave exactly one for the last row (it goes to column 0), or one
    extra row is appended (`extra_row`).
    """
    name = "HSUM"

    def __init__(self, cols, rows, ultrascale, extra_row=False):
        super().__init__(cols, rows)
        self.ultrascale = ultrascale
        self.extra_row = extra_row
        if extra_row:
            self.name = "HSUM+1"

    def tap_op(self, lay, col, row):
        if col == 0:
            return Op.PADpBxp
        if row == 0:
            return Op.ADpBx
        if row == self.rows - 1 and self.ultrascale:
            return Op.IPADpBxpp
        return Op.PADpBxp

    def idle_cell(self, lay, col, row):
        if (self.extra_row and row == self.rows - 2) or col == 0:
            lay.op(col, row, Op.PADpBxp)        # P = P + 0
        else:
            _pip(lay, col, row)


class DecimDROW(DecimStrategy):
    """Dual row (7-series): two rows, the sum runs along the PCIN chain inside each row
    (P = PCIN + product, nothing is kept in P between rows). The second row is not full, so
    the last column is free there and adds the second row to the first: P = P + PCIN."""
    name = "DROW"

    def tap_op(self, lay, col, row):
        return Op.ADpBx if col == 0 else Op.IADpBxp

    def idle_cell(self, lay, col, row):
        if col == self.cols - 1:
            _pip(lay, col, row)
        else:
            _idle(lay, col, row)


class DecimVSUM(DecimStrategy):
    """Vertical sum (7-series): every row is summed along the PCIN chain, an extra column at
    the end of the chain holds no products and accumulates the row sums in its P."""
    name = "VSUM"
    sum_column = True

    def tap_op(self, lay, col, row):
        return Op.ADpBx if col == 0 else Op.IADpBxp

    def sum_cell(self, lay, col, row):
        if row == 0:
            lay.op(col, row, Op.IADpBxp)        # P = PCIN, starts the output sample
        else:
            _pip(lay, col, row)


class DecimHSTEP(Strategy):
    """Half-band decimator, stepped sum (7-series).

    One output is a single sum that runs through all columns, as in STEP and POLY: column 0
    starts it with OP_CADpBxp (centre sample and rounding), every other column takes it over
    with OP_IADpBxp in the row in which the column on its left finishes, and accumulates with
    OP_PADpBxp. No column or row is spent on collecting, so `cols` columns hold cols * rows
    products, as HSUM does on UltraScale. Columns on the left run up to cols - 1 output
    periods ahead and get the inner tap pairs. Loads are those of the common decimator frame:
    row 0 takes the centre-branch sample (C of column 0), row rows // 2 the filtered-branch
    sample (A and D of every column).
    """
    name = "STEP"

    def __init__(self, cols, rows, cells):
        super().__init__(cols, rows)
        self.cells = cells          # (col, row) -> (opcode, B, A address, D address, C address)

    @staticmethod
    def plan(st, target, cols, rows):
        """Cells of the layout, or None when a tap falls outside the delay lines."""
        T, step = rows, rows // 2
        taps = st.pair_taps()
        if step < 1 or cols * T < len(taps):
            return None
        first = [(c - cols + 1) * (T - 1) for c in range(cols)]     # the last column works in rows 0 .. T-1
        pos = sorted(((c, t) for c in range(cols) for t in range(first[c], first[c] + T)), key=lambda q: q[1] + q[0])
        inner = sorted(taps, key=lambda q: -min(q[1], q[2]))
        centre = (taps[0][1] + taps[0][2]) // 2
        cells = {}
        for j, (c, t) in enumerate(pos):
            b, a, d = inner[j] if j < len(inner) else (0, None, None)
            period, row = t // T, t % T
            adv = period + (1 if row > step else 0)                 # filtered-branch loads up to this cell
            if t != first[c]:
                op = Op.PADpBxp
            else:
                op = Op.CADpBxp if c == 0 else Op.IADpBxp
            cc = centre + period + (1 if row > 0 else 0) if op == Op.CADpBxp else 0
            aa, dd = (0, 0) if a is None else (a + adv, d + adv)
            if not (0 <= aa < target.ad_depth and 0 <= dd < target.ad_depth and 0 <= cc < target.c_depth):
                return None
            cells[(c, row)] = (op, b, aa, dd, cc)
        return cells

    def place(self, lay):
        cols, rows = self.cols, self.rows
        step = rows // 2
        for col in range(cols):
            for row in range(rows):
                op, b, a, d, c = self.cells[(col, row)]
                lay.op(col, row, op, b, a, d, c=c, relative=False)
                if row == 0:
                    lay.load(col, row, c=(col == 0), advance=False)
                elif row == step:
                    lay.load(col, row, a=True, d=True, advance=False)
                if col < cols - 1:
                    lay.bypass(col, row)
                elif row == rows - 1:
                    lay.produce(col, row)


def plan_decimator(lay):
    st = lay.stage
    t = lay.target
    muls = st.mul_count()
    cols = math.ceil(muls / lay.rows_max)       # the budget, and no more rows than a tile holds
    rows = math.ceil(muls / cols)
    if cols == 1:
        return DecimSCOL(1, rows)
    if t.ultrascale:
        return DecimHSUM(cols, rows, True)
    if rows == 2 and muls % cols != 0:
        return DecimDROW(cols, rows)
    if muls % cols == 1:
        return DecimHSUM(cols, rows, False)
    if lay.rows_max > rows:
        return DecimHSUM(cols, rows + 1, False, extra_row=True)
    if st.kind == SYMMETRIC:
        # the stepped sum needs no sum column
        found = _step_search(st.pair_taps(), st.ratio, cols, max(rows, st.ratio), t.ad_depth)
        if found is not None:
            return DecimSTEP(cols, max(rows, st.ratio), found[0], found[1])
    else:
        cells = DecimHSTEP.plan(st, t, cols, rows)
        if cells is not None:
            return DecimHSTEP(cols, rows, cells)
    return DecimVSUM(cols + 1, rows)


# ---------------------------------------------------------------------- long decimators

class DecimSTEP(Strategy):
    """Symmetric decimator that is longer than the delay lines: stepped sum, selective loads.

    Two things differ from the regular decimator layouts.

    Selective loads. A tile consumes every input sample but loads only some of the N input
    phases (N = decimation) into its A/D lines, so the lines reach N / (phases loaded) times
    further back. A tap pair can be computed by a tile that loads the phases of both of its
    samples.

    Stepped sum. One output is a single sum that runs through all columns, as in POLY: column 0
    starts it (OP_RADpBx), every other column takes it over with OP_IADpBxp in the row in
    which the column on the left finishes, and accumulates with OP_PADpBxp. Each column works
    `rows` clocks on an output and starts `rows - 1` clocks after the one on its left. No cell
    is spent on collecting the columns, and only opcodes 0..3 are used: one table serves
    7-series and UltraScale.

    Later columns see newer samples, so a pair is computed where both of its samples are
    inside the line: the planner finds the phases of every column and the cell of every pair.
    """
    name = "STEP"

    def __init__(self, cols, rows, phases, cells):
        super().__init__(cols, rows)
        self.phases = phases        # per column: input phases loaded into A/D
        self.cells = cells          # (col, row) -> (first cell of the block, B, A address, D address)

    def place(self, lay):
        st = lay.stage
        cols, rows, n = self.cols, self.rows, st.ratio
        step = rows // n
        for col in range(cols):
            for row in range(rows):
                first, b, a, d = self.cells[(col, row)]
                op = Op.PADpBxp if not first else (lay.rnd_op() if col == 0 else Op.IADpBxp)
                lay.op(col, row, op, b, a, d, relative=False)
                if row % step == 0 and row // step < n:
                    ld = (row // step) in self.phases[col]
                    lay.load(col, row, a=ld, d=ld, advance=False)
                if col < cols - 1:
                    lay.bypass(col, row)
                elif (col * (rows - 1) + rows - 1) % rows == row:
                    lay.produce(col, row)           # last cell of the last column


def _match(adj, count):
    """Bipartite matching: adj[i] = slots allowed for item i. Returns item -> slot or None."""
    owner = {}

    def augment(i, seen):
        for s in adj[i]:
            if s in seen:
                continue
            seen.add(s)
            if s not in owner or augment(owner[s], seen):
                owner[s] = i
                return True
        return False

    for i in sorted(range(count), key=lambda i: len(adj[i])):
        if not augment(i, set()):
            return None
    return {i: s for s, i in owner.items()}


def _step_search(pairs, n, cols, rows, depth):
    """Phases per column and a cell per tap pair for DecimSTEP, or None.

    Time is counted in clocks, row 0 of the period of output 0 is clock 0. Input sample s is
    consumed at clock rows * (s // n) + step * (s % n). Column c works on output 0 in clocks
    c * (rows - 1) .. c * (rows - 1) + rows - 1. Tap k of output 0 is sample m0 - k.
    """
    step = rows // n

    def clock(s):
        return rows * (s // n) + step * (s % n)

    def newest(t):
        """Last sample consumed before clock t (a cell reads the lines before its own load)."""
        s = n * (t // rows) + n - 1
        while clock(s) >= t:
            s -= 1
        return s

    def count(lo, hi, phases):
        """Loaded samples in (lo, hi]."""
        return sum((hi - p) // n - (lo - p) // n for p in phases)

    slots = [(c, q) for c in range(cols) for q in range(rows)]
    seen_at = {(c, q): newest(c * (rows - 1) + q) for (c, q) in slots}
    full = frozenset(range(n))

    for m0 in range(seen_at[slots[-1]], seen_at[slots[0]] - 2 * n - 1, -1):
        cls = [frozenset(((m0 - a) % n, (m0 - d) % n)) for (b, a, d) in pairs]
        types = sorted(set(cls), key=lambda ph: (len(ph), sorted(ph)))
        if full not in types:
            types.append(full)

        # ok[type][slot] = {pair: (A address, D address)}
        ok = []
        for ph in types:
            tab = {}
            for sl in slots:
                e = seen_at[sl]
                fit = {}
                for i, (b, a, d) in enumerate(pairs):
                    if not cls[i] <= ph or m0 - a > e:
                        continue
                    ad, dd = count(m0 - a, e, ph), count(m0 - d, e, ph)
                    if max(ad, dd) < depth:
                        fit[i] = (ad, dd)
                tab[sl] = fit
            ok.append(tab)

        def solve(chosen):
            adj = [[] for _ in pairs]
            for sl in slots:
                c = sl[0]
                use = (chosen[c],) if c < len(chosen) else range(len(types))
                for i in set().union(*(ok[ti][sl] for ti in use)):
                    adj[i].append(sl)
            m = _match(adj, len(pairs))
            if m is None:
                return None
            if len(chosen) == cols:
                return chosen, m
            for ti in range(len(types)):
                r = solve(chosen + [ti])
                if r is not None:
                    return r
            return None

        r = solve([])
        if r is None:
            continue
        chosen, m = r
        cells = {}
        for (c, q) in slots:
            cells[(c, (c * (rows - 1) + q) % rows)] = (q == 0, 0, 0, 0)
        used = [set() for _ in range(cols)]
        for i, (c, q) in m.items():
            ad, dd = ok[chosen[c]][(c, q)][i]
            cells[(c, (c * (rows - 1) + q) % rows)] = (q == 0, pairs[i][0], ad, dd)
            used[c] |= cls[i]
        # a column loads the phases its pairs were addressed with, or nothing if it has none
        phases = [types[chosen[c]] if used[c] else frozenset() for c in range(cols)]
        return phases, cells, m0
    return None


def plan_step_decimator(lay):
    st = lay.stage
    t = lay.target
    n = st.ratio
    pairs = st.pair_taps()
    if lay.rows_max < n:
        raise LayoutError("%s: %d rows cannot take in %d samples per period; lower the input rate" %
                          (st.name, lay.rows_max, n))
    for cols in range(math.ceil(len(pairs) / lay.rows_max), t.stages + 1):
        rows = max(n, math.ceil(len(pairs) / cols))
        found = _step_search(pairs, n, cols, rows, t.ad_depth)
        if found is not None:
            phases, cells, m0 = found
            log.debug("%s: STEP m0=%d, phases per column: %s", st.name, m0,
                      " ".join("".join(str(p) for p in sorted(ph)) or "-" for ph in phases))
            return DecimSTEP(cols, rows, phases, cells)
    raise LayoutError("%s: %d taps do not fit delay lines of %d samples on %d tiles, also with selective loads" %
                      (st.name, st.length(), t.ad_depth, t.stages))


# ---------------------------------------------------------------------- half-band interpolators

class InterpHSUM(Strategy):
    """Half-band x2 interpolator, horizontal sum.

    Per input sample the last column produces two outputs: the centre-tap phase in row 0 (the
    delayed input sample itself, one product with B = unity) and the filtered phase in the
    last row. The filtered phase is accumulated per column and added along the PCIN chain in
    the last row, as in the decimator HSUM. Every column loads the new sample in row 0.
    """
    name = "HSUM"

    def __init__(self, cols, rows, ultrascale):
        super().__init__(cols, rows)
        self.ultrascale = ultrascale

    def place(self, lay):
        st = lay.stage
        C, R = self.cols, self.rows
        taps = st.pair_taps()
        idx = 0
        for i in range(R):
            for no in range(C):
                last_col = no == C - 1
                last_row = i == R - 1
                # Last column, row 1 opens the filtered phase: its P still holds the centre
                # sample produced by row 0, so it must not accumulate P.
                fresh = last_col and i == 1
                if idx < len(taps):
                    b, a, d = taps[idx]
                    if last_row and no > 0:
                        if fresh:
                            lay.op(no, i, Op.IADpBxp, b, a, d)
                            idx += 1
                        elif self.ultrascale:
                            lay.op(no, i, Op.IPADpBxpp, b, a, d)
                            idx += 1
                        else:
                            _pip(lay, no, i)
                    elif i == 0 and last_col:
                        m = 1 + (a + d) // 2                    # centre of the filtered branch
                        lay.op(no, i, Op.ADpBx, lay.target.unity, m, m)
                        lay.load(no, i, a=True, d=True)
                        lay.produce(no, i)
                    elif i == 1 and last_col:
                        lay.op(no, i, lay.rnd_op() if C == 1 else Op.ADpBx, b, a, d)
                        idx += 1
                    elif i == 0:
                        lay.op(no, i, lay.rnd_op() if no == 0 else Op.ADpBx, b, a, d)
                        lay.load(no, i, a=True, d=True)
                        idx += 1
                    else:
                        lay.op(no, i, Op.PADpBxp, b, a, d)
                        idx += 1
                elif last_row and no > 0:
                    if fresh:
                        _idle(lay, no, i)
                    else:
                        _pip(lay, no, i)
                else:
                    lay.op(no, i, Op.PADpBxp)                   # P = P + 0

                if not last_col:
                    lay.bypass(no, i)
                elif last_row:
                    lay.produce(no, i)
        if idx != len(taps):
            raise LayoutError("%s: %s %dx%d holds %d of %d products" % (st.name, self.name, C, R, idx, len(taps)))
        _check_interp(lay)


class InterpVSUM(Strategy):
    """Half-band x2 interpolator, vertical sum (7-series).

    Rows are summed along the PCIN chain (P = PCIN + product). The last column produces the
    centre-tap phase in row 0 and collects the filtered phase from the chain. With two rows
    and two columns nothing more is needed: column 0 accumulates both rows itself. Wider
    layouts add the rows in the last two columns with P = P + PCIN.
    """
    name = "VSUM"

    def place(self, lay):
        st = lay.stage
        C, R = self.cols, self.rows
        if C == 2 and R > 2:
            raise LayoutError("%s: interpolator VSUM with 2 columns takes 2 rows, %d requested" % (st.name, R))
        taps = st.pair_taps()
        idx = 0
        for i in range(R):
            for no in range(C):
                last_col = no == C - 1
                if no == C - 2 and i == 1 and C > 2:
                    _pip(lay, no, i)
                elif idx < len(taps):
                    b, a, d = taps[idx]
                    if no == 0:
                        if C == 2 and i == 1:
                            lay.op(no, i, Op.PADpBxp, b, a, d)
                        elif i == 0:
                            lay.op(no, i, lay.rnd_op(), b, a, d)
                        else:
                            lay.op(no, i, Op.ADpBx, b, a, d)
                        idx += 1
                    elif last_col and i == 0:
                        m = 1 + (a + d) // 2
                        lay.op(no, i, Op.ADpBx, lay.target.unity, m, m)
                        lay.produce(no, i)
                    elif last_col and i > 1:
                        _pip(lay, no, i)
                    else:
                        lay.op(no, i, Op.IADpBxp, b, a, d)
                        idx += 1
                else:
                    lay.op(no, i, Op.IADpBxp)                   # P = PCIN + 0

                if i == 0:
                    lay.load(no, i, a=True, d=True)
                if not last_col:
                    lay.bypass(no, i)
                elif i == R - 1:
                    lay.produce(no, i)
        if idx != len(taps):
            raise LayoutError("%s: %s %dx%d holds %d of %d products" % (st.name, self.name, C, R, idx, len(taps)))
        _check_interp(lay)


class InterpSTEP(Strategy):
    """Half-band x2 interpolator, stepped sum (7-series).

    The filtered phase is one sum that runs through all columns, as in POLY and in the
    decimator STEP: column 0 starts it (OP_RADpBx), every other column takes it over with
    OP_IADpBxp in the row in which the column on its left finishes, and accumulates with
    OP_PADpBxp. The last column emits the centre-tap sample in row 0 and the filtered phase in
    the last row, so it holds rows - 1 products and every other column `rows`: no cell is
    spent on collecting the columns. Early columns run ahead of the output by up to
    (cols - 1) input periods and get the inner tap pairs, which need neither the newest nor
    the oldest sample. Only opcodes 0..3 are used.
    """
    name = "STEP"

    def place(self, lay):
        st = lay.stage
        C, T = self.cols, self.rows
        taps = st.pair_taps()
        # block of column c: rows first[c] .. first[c + 1], negative rows are earlier input periods
        first = [0] * (C + 1)
        first[C] = T - 1
        first[C - 1] = 1
        for c in range(C - 2, -1, -1):
            first[c] = first[c + 1] - T + 1
        pos = [(c, t) for c in range(C) for t in range(first[c], first[c + 1] + 1)]
        if len(pos) < len(taps):
            raise LayoutError("%s: %s %dx%d holds %d of %d products" % (st.name, self.name, C, T, len(pos), len(taps)))
        pos.sort(key=lambda q: q[1] + q[0])
        inner = sorted(taps, key=lambda q: -min(q[1], q[2]))

        # row 0 loads the new sample after reading, later rows see it at address 0
        def addr(delay, t):
            return t // T + delay - (1 if t % T == 0 else 0)

        cells = {}
        for j, (c, t) in enumerate(pos):
            b, a, d = inner[j] if j < len(inner) else (0, None, None)
            op = Op.PADpBxp if t != first[c] else (lay.rnd_op() if c == 0 else Op.IADpBxp)
            cells[(c, t % T)] = (op, b, a, d, t)
        used = [(a, d, t) for (op, b, a, d, t) in cells.values() if a is not None]
        a0 = max(0, -min(addr(min(a, d) + 1, t) for a, d, t in used))
        m = 1 + (taps[0][1] + taps[0][2]) // 2                  # centre of the filtered branch
        for c in range(C):
            for i in range(T):
                if c == C - 1 and i == 0:
                    lay.op(c, i, Op.ADpBx, lay.target.unity, m + a0, m + a0, relative=False)
                else:
                    op, b, a, d, t = cells[(c, i)]
                    if a is None:
                        lay.op(c, i, op, relative=False)
                    else:
                        lay.op(c, i, op, b, addr(a + 1, t) + a0, addr(d + 1, t) + a0, relative=False)
                if i == 0:
                    lay.load(c, i, a=True, d=True, advance=False)
                if c < C - 1:
                    lay.bypass(c, i)
                elif i == 0 or i == T - 1:
                    lay.produce(c, i)
        _check_interp(lay)


def _check_interp(lay):
    """Every tile must take in the sample once per period and the last one must emit two."""
    name = lay.stage.name
    for c, column in enumerate(lay.columns):
        if sum(ins.consume for ins in column.cells) != 1:
            raise LayoutError("%s: column %d does not consume the input sample; the rates leave no room "
                              "for an interpolator" % (name, c))
    if sum(ins.produce for ins in lay.columns[-1].cells) != lay.stage.ratio:
        raise LayoutError("%s: the layout does not produce %d outputs per input sample" % (name, lay.stage.ratio))


def plan_halfband_interpolator(lay):
    st = lay.stage
    t = lay.target
    muls = st.mul_count() + 1           # one extra cell for the centre-tap sample
    instrs = lay.budget
    cols = math.ceil(muls / instrs)
    if cols == 1:
        # exactly the rows needed; the tile then waits in row 0 for the next input sample.
        # pad_idle (UltraScale): the whole budget, padded with P = P + 0
        pad = t.ultrascale and lay.pad_idle
        return InterpHSUM(1, min(instrs, t.cmd_depth) if pad else muls, t.ultrascale)
    if t.ultrascale:
        # every cell but the centre one can hold a product
        rows = min(instrs, t.cmd_depth) if lay.pad_idle else max(2, math.ceil(muls / cols))
        return InterpHSUM(cols, rows, True)

    # 7-series: collecting the columns costs cells. HSUM loses the last row of columns 1..,
    # VSUM loses rows 1.. of the last column.
    h_cols = (cols - 1 + muls + instrs - 1) // instrs
    v_cols = (instrs - 1 + muls + instrs - 1) // instrs
    if muls == 4 and instrs == 2:
        # 2x2 VSUM needs no collecting cells at all
        h_cols = 3
        v_cols = 2
    vsum = (v_cols < h_cols and v_cols > 2) or instrs == 2
    if cols < (v_cols if vsum else h_cols) or (vsum and instrs > 2):
        # a stepped sum spends no cells on collecting the columns; VSUM is kept for two rows only
        return InterpSTEP(cols, min(instrs, t.cmd_depth) if lay.pad_idle else max(2, math.ceil(muls / cols)))
    if vsum:
        return InterpVSUM(v_cols, instrs)
    return InterpHSUM(h_cols, (cols - 1 + muls + h_cols - 1) // h_cols, False)


# ---------------------------------------------------------------------- polyphase interpolators

class InterpPOLY(Strategy):
    """Polyphase xL interpolator for an L-th band (Nyquist) prototype.

    Output phase p is y[L*n + p] = sum_k h[L*k + p] * x[n - k]. One phase is the input sample
    itself (the centre tap); the others are not symmetric, so the pre-adder cannot pair taps:
    every tap is one product with A = D, i.e. (x + x) * B.

    Schedule (T = L*R rows per input sample, R rows between two outputs):
      * the last column emits the copy at row 0 and phase s (s = 1..L-1) at row s*R, so the
        outputs are evenly spaced;
      * a phase is summed along a chain through all columns. A column works on it in a block
        of consecutive rows: OP_IADpBxp (PCIN + product, takes over the sum of the left column
        in the row that column finishes it), then OP_PADpBxp. Column 0 starts with OP_RADpBx;
      * blocks are built backwards from the last column; every column but the last uses all
        T rows, the last one R per phase plus the copy.
    Columns therefore work on outputs of different input samples at the same time; the delay
    addresses account for the loads in between. Only opcodes 0..3 are used, so one table
    serves 7-series and UltraScale.
    """
    name = "POLY"

    def __init__(self, cols, rows, R, blocks, slots):
        super().__init__(cols, rows)
        self.R = R
        self.blocks = blocks
        self.slots = slots

    @staticmethod
    def schedule(cols, L, R):
        """blk[col][phase] = (first row, last row) of the block, rows may be negative
        (previous input periods)."""
        T = L * R
        blk = [None] * cols
        blk[cols - 1] = {s: ((s - 1) * R + 1, s * R) for s in range(1, L)}
        for c in range(cols - 2, -1, -1):
            ends = sorted((blk[c + 1][s][0], s) for s in range(1, L))
            prev = ends[-1][0] - T
            blk[c] = {}
            for e, s in ends:
                blk[c][s] = (prev + 1, e)
                prev = e
        return blk

    def place(self, lay):
        st = lay.stage
        L, R, T = st.ratio, self.R, self.rows
        cols, blk, slots = self.cols, self.blocks, self.slots

        # cells[(col, row)] = (kind, coefficient, delay, t)
        cells = {}

        def put(c, t, kind, v, d):
            if (c, t % T) in cells:
                raise LayoutError("%s: internal error, cell (%d, %d) used twice" % (st.name, c, t % T))
            cells[(c, t % T)] = (kind, v, d, t)

        put(cols - 1, 0, "copy", slots[0][0][0], slots[0][0][1])
        for s in range(1, L):
            # oldest samples first: early columns run ahead of the output, which keeps the addresses small
            taps = sorted(slots[s], key=lambda q: -q[1])
            pos = [(c, t) for c in range(cols) for t in range(blk[c][s][0], blk[c][s][1] + 1)]
            pos.sort(key=lambda q: q[1] + q[0])
            for j, (c, t) in enumerate(pos):
                v, d = taps[j] if j < len(taps) else (0, None)
                kind = "acc" if t != blk[c][s][0] else ("first" if c == 0 else "prev")
                put(c, t, kind, v, d)

        # row 0 loads the new sample after reading, later rows see it at address 0
        def addr(d, t):
            return t // T + d - (1 if t % T == 0 else 0)

        a0 = -min(addr(d, t) for (kind, v, d, t) in cells.values() if d is not None)

        opcode = {"copy": Op.ADpBx, "first": lay.rnd_op(), "prev": Op.IADpBxp, "acc": Op.PADpBxp}
        for c in range(cols):
            for i in range(T):
                kind, v, d, t = cells.get((c, i), ("acc", 0, None, 0))
                a = 0 if d is None else addr(d, t) + a0
                lay.op(c, i, opcode[kind], v, a, a, relative=False)
                if i == 0:
                    lay.load(c, i, a=True, d=True, advance=False)
                if c < cols - 1:
                    lay.bypass(c, i)
                elif i % R == 0:
                    lay.produce(c, i)


def plan_polyphase(lay):
    st = lay.stage
    L = st.ratio
    hc = st.coeffs
    unity = lay.target.unity
    r_max = lay.rows_max // L
    if r_max < 1:
        raise LayoutError("%s: a x%d interpolator needs at least %d instructions per input sample, %d available" %
                          (st.name, L, L, lay.rows_max))

    phases = [[(hc[i], i // L) for i in range(p, len(hc), L) if hc[i] != 0] for p in range(L)]
    pc = [p for p in range(L) if len(phases[p]) == 1 and phases[p][0][0] == unity]
    if len(pc) != 1:
        raise LayoutError("%s: not an L-th band filter, exactly one phase must be the single tap %d" % (st.name, unity))
    pc = pc[0]
    # production order: slot 0 is the copy; a phase that wraps belongs to the next input sample
    slots = [[(v, k - (pc + s) // L) for (v, k) in phases[(pc + s) % L]] for s in range(L)]

    def fit(R):
        """Fewest columns that hold all taps with R rows per output, and their blocks."""
        cols = 1
        while True:
            blk = InterpPOLY.schedule(cols, L, R)
            if all(sum(b[s][1] - b[s][0] + 1 for b in blk) >= len(slots[s]) for s in range(1, L)):
                return cols, blk
            cols += 1
            if cols > lay.target.stages:
                raise LayoutError("%s: does not fit %d tiles at %d rows per input sample" %
                                  (st.name, lay.target.stages, L * R))

    R = r_max
    cols, blk = fit(R)
    if not lay.pad_idle:
        # the shortest period that needs no more tiles than the whole budget does
        for r in range(1, r_max):
            try:
                c, b = fit(r)
            except LayoutError:
                continue
            if c <= cols:
                R, cols, blk = r, c, b
                break
    log.debug("%s: POLY L=%d taps/phase=%s R=%d (budget allows %d)", st.name, L, [len(q) for q in slots], R, r_max)
    return InterpPOLY(cols, L * R, R, blk, slots)


class InterpGPOLY(Strategy):
    """Polyphase xL interpolator for a general linear-phase prototype (kind "polyphase").

    Like POLY, but no phase is a copy of the input: every output phase is a sum chain that
    ends in the last column at row s*R. A phase whose taps mirror onto themselves pairs them
    in the pre-adder, (x[a] + x[d]) * B, and needs half the products of the other phases. The
    phases therefore need different numbers of cells, and a chain may start in a later column
    than column 0: a column splits its T rows among the phases that have started, each block
    ending in the row where the next column takes the sum over. Only opcodes 0..3 are used, so
    one table serves 7-series and UltraScale.
    """
    name = "GPOLY"

    def __init__(self, cols, rows, R, blocks, slots):
        super().__init__(cols, rows)
        self.R = R
        self.blocks = blocks
        self.slots = slots

    @staticmethod
    def schedule(cols, L, R, start):
        """blk[col] = {phase: (first row, last row)} for the phases that have started in that
        column (start[phase] <= col); rows may be negative (previous input periods)."""
        T = L * R
        blk = [None] * cols
        blk[cols - 1] = {s: ((s - 1) * R + 1, s * R) for s in range(L)}
        for c in range(cols - 2, -1, -1):
            ends = sorted((blk[c + 1][s][0], s) for s in range(L) if start[s] <= c)
            if not ends:
                return None
            prev = ends[-1][0] - T
            blk[c] = {}
            for e, s in ends:
                blk[c][s] = (prev + 1, e)
                prev = e
        return blk

    def place(self, lay):
        st = lay.stage
        L, R, T = st.ratio, self.R, self.rows
        cols, blk, slots = self.cols, self.blocks, self.slots

        # cells[(col, row)] = (kind, coefficient, delay of A, delay of D, t)
        cells = {}
        for s in range(L):
            # oldest samples first: early columns run ahead of the output, which keeps the addresses small
            taps = sorted(slots[s], key=lambda q: -max(q[1], q[2]))
            pos = [(c, t) for c in range(cols) if s in blk[c] for t in range(blk[c][s][0], blk[c][s][1] + 1)]
            pos.sort(key=lambda q: q[1] + q[0])
            first = min(c for c in range(cols) if s in blk[c])
            for j, (c, t) in enumerate(pos):
                v, da, dd = taps[j] if j < len(taps) else (0, None, None)
                kind = "acc" if t != blk[c][s][0] else ("first" if c == first else "prev")
                if (c, t % T) in cells:
                    raise LayoutError("%s: internal error, cell (%d, %d) used twice" % (st.name, c, t % T))
                cells[(c, t % T)] = (kind, v, da, dd, t)

        # row 0 loads the new sample after reading, later rows see it at address 0
        def addr(d, t):
            return t // T + d - (1 if t % T == 0 else 0)

        a0 = -min(addr(d, t) for (kind, v, da, dd, t) in cells.values() if da is not None for d in (da, dd))

        opcode = {"first": lay.rnd_op(), "prev": Op.IADpBxp, "acc": Op.PADpBxp}
        for c in range(cols):
            for i in range(T):
                kind, v, da, dd, t = cells[(c, i)]
                a = 0 if da is None else addr(da, t) + a0
                d = 0 if dd is None else addr(dd, t) + a0
                lay.op(c, i, opcode[kind], v, a, d, relative=False)
                if i == 0:
                    lay.load(c, i, a=True, d=True, advance=False)
                if c < cols - 1:
                    lay.bypass(c, i)
                elif i % R == 0:
                    lay.produce(c, i)


def plan_general_polyphase(lay):
    st = lay.stage
    L = st.ratio
    r_max = lay.rows_max // L
    if r_max < 1:
        raise LayoutError("%s: a x%d interpolator needs at least %d instructions per input sample, %d available" %
                          (st.name, L, L, lay.rows_max))
    # slots[p] = products of output phase p: y[L*n + p] = sum (x[n - a] + x[n - d]) * B
    slots = st.phase_products()
    need = [len(q) for q in slots]

    def fit(R):
        """Fewest columns that hold all products with R rows per output, and their blocks."""
        for cols in range(1, lay.target.stages + 1):
            best = None
            for start in itertools.product(range(cols), repeat=L):
                if min(start) != 0:
                    continue
                blk = InterpGPOLY.schedule(cols, L, R, start)
                if blk is None:
                    continue
                if all(sum(b[s][1] - b[s][0] + 1 for b in blk if s in b) >= need[s] for s in range(L)):
                    # chains as long as possible: fewer products per column and phase
                    if best is None or sum(start) < best[0]:
                        best = (sum(start), blk)
            if best:
                return cols, best[1]
        raise LayoutError("%s: does not fit %d tiles at %d rows per input sample" %
                          (st.name, lay.target.stages, L * R))

    R = r_max
    cols, blk = fit(R)
    if not lay.pad_idle:
        # the shortest period that needs no more tiles than the whole budget does
        for r in range(1, r_max):
            try:
                c, b = fit(r)
            except LayoutError:
                continue
            if c <= cols:
                R, cols, blk = r, c, b
                break
    log.debug("%s: GPOLY L=%d products/phase=%s R=%d (budget allows %d)", st.name, L, need, R, r_max)
    return InterpGPOLY(cols, L * R, R, blk, slots)


# (filter kind, is interpolator) -> planner
PLANNERS = {
    (HALFBAND, False): plan_decimator,
    (SYMMETRIC, False): plan_decimator,
    (HALFBAND, True): plan_halfband_interpolator,
    (NYQUIST, True): plan_polyphase,
    (POLYPHASE, True): plan_general_polyphase,
}
