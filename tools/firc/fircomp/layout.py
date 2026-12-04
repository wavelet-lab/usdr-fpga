"""Universal layout: schedules one filter stage on a grid of DSP tiles.

A Layout is a grid, `columns` (tiles) by `rows` (instructions executed in a loop). Building one is

    budget    rows the stage may use: tile clocks per input sample (interpolator) or per
              output sample (decimator)
    plan      a planner picks the strategy and the grid size from the budget and the target
    place     the strategy fills the cells through the Layout primitives op / load / produce /
              bypass, which keep track of delay-line addresses and check the target limits

doc/firc.md describes every strategy in detail; the class docstrings here are the short form.
"""
import logging
import math

from .filters import HALFBAND, SYMMETRIC, NYQUIST
from .ir import Instr, Op, LOAD_A, LOAD_D, LOAD_C
from .target import LayoutError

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
            raise LayoutError("%s: delay-line address out of range, a=%d d=%d (max %d), c=%d (max %d); "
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


def plan_decimator(lay):
    st = lay.stage
    t = lay.target
    muls = st.mul_count()
    cols = math.ceil(muls / lay.budget)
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
    return DecimVSUM(cols + 1, rows)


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
    if (v_cols < h_cols and v_cols > 2) or instrs == 2:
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


# (filter kind, is interpolator) -> planner
PLANNERS = {
    (HALFBAND, False): plan_decimator,
    (SYMMETRIC, False): plan_decimator,
    (HALFBAND, True): plan_halfband_interpolator,
    (NYQUIST, True): plan_polyphase,
}
