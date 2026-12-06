# firc: FIR microcode compiler

`firc.py` compiles a chain of decimating or interpolating FIR filters into the microcode of the
reconfigurable DSP-tile filter row, `reconf_dsp_fir`. The engine, its microcode and the filter
layouts are described in [lib/dsp/reconf_dsp_fir.md](../../../lib/dsp/reconf_dsp_fir.md).

1. [Files](#1-files)
2. [Command line](#2-command-line)
3. [Hardware model](#3-hardware-model)
4. [Filter data file](#4-filter-data-file)
5. [Building a chain](#5-building-a-chain)
6. [Scheduling one stage](#6-scheduling-one-stage)
7. [Layout strategies](#7-layout-strategies)
8. [Backend and output formats](#8-backend-and-output-formats)
9. [Testing](#9-testing)
10. [Extending the compiler](#10-extending-the-compiler)
11. [Behaviour kept for compatibility](#11-behaviour-kept-for-compatibility)

## 1. Files

Paths are relative to `tools/firc/`.

| File | Role |
|---|---|
| `firc.py` | Frontend: command line, output files |
| `fir_filters.py` | Default filter data: coefficients, filter stages, chain configurations |
| `fircomp/target.py` | `Target`: every hardware constant (tiles, program depth, field widths, family) |
| `fircomp/ir.py` | `Op`, `Instr`: what one tile does in one clock, no bit encoding |
| `fircomp/filters.py` | `Stage`, `Config`, loader of the data file |
| `fircomp/layout.py` | `Layout` (universal scheduling grid) and the strategies |
| `fircomp/compiler.py` | `compile_chain`: stages side by side on the tile row, `Program` |
| `fircomp/backend.py` | `Backend`: instruction encoding, binary streams, RLE, C / Verilog text |
| `fircomp/cgen.py` | `--c-lib`: C tables of all configurations of the selected grades |
| `firc_generic.h`, `firc_generic.c` | C types, table search and RLE decoder the `--c-lib` tables are used with |
| `test_firc_rtl.py` | RTL simulation: padded and compact interpolator schedules give the same samples |
| `doc/plot_s21_int.py` | Plots \|S21\| of chains from the data file: configurations (`-c`), single filters (`-s`), ad-hoc chains (`--chain`), or a selection by `--type int\|dec`, `--kind` and `-n N`. `--help` lists the options |

Data flows one way:

```
fir_filters.py --load_library--> Stage / Config
                                      |
            Target --------> Layout.schedule (per stage) --> compile_chain --> Program
                                                                                  |
            Target -----------------------------------------------------------> Backend --> bin / stream / C / Verilog
```

## 2. Command line

```
firc.py --list                                    filters and configurations of the data file
firc.py -c i128x -o prog.bin                      one configuration to a microcode image
firc.py -c 8x --ratio 2 --c fir.h --verilog fir.vh -v
firc.py --chain dec3_1,dec2_0 --fdsp 400e6 --fin 100e6 --family 7series --listing -
firc.py -c 5x --addr-ad-width 6 --no-encode --stream raw.bin
```

| Option | Meaning |
|---|---|
| `-f FILE` | filter data file, default `fir_filters.py` next to `firc.py` |
| `-c NAME` | configuration from `CONFIGS` |
| `--chain F1,F2,..` | ad-hoc chain of filter names, first stage first; empty string = bypass |
| `-l`, `--list` | list filters and configurations |
| `--fdsp HZ` | tile clock, default 1000e6 |
| `--fin HZ` / `--ratio R` | input sample rate, or `fdsp / fin`; default is the `ratio` of the configuration |
| `--stages N` | number of tiles, default 8 |
| `--depth N` | instructions per tile, default 32 |
| `--b-width`, `--addr-ad-width`, `--addr-c-width` | instruction field widths, defaults 18 / 5 / 4 |
| `--family us\|7series` | DSP family, default `us` |
| `--rounding` / `--no-rounding` | round half up at the output (default) or truncate |
| `--pad-idle` | interpolators: pad the schedule with do-nothing rows up to the clock budget (section 7.11) |
| `-o FILE`, `--bin FILE` | microcode image, binary (`prog.bin` format) |
| `--stream FILE` | bit-serial configuration stream, binary |
| `--c FILE` | configuration stream as a C array |
| `--verilog FILE` | configuration stream as a Verilog vector |
| `--ucode-verilog FILE` | microcode image as a Verilog concatenation |
| `--listing FILE` | program listing |
| `--no-encode` | do not RLE-compress the configuration stream (`--stream`, `--c`, `--verilog`) |
| `--name SYM` | C / Verilog symbol; default `comp_fir_data`, `orig_fir_data` with `--no-encode` |
| `--c-lib BASE` | write `BASE.h` and `BASE.c` with every configuration of the selected grades (section 8.5); symbol prefix `--name`, default `firc` |
| `--grade G1[,G2..]` | grades for `--c-lib`: `std`, `rej`, `flat`; default `std` |
| `-v` | per-stage report and the schedule grid of every stage; `-vv` adds the listing |
| `-q` | errors only |

`FILE` may be `-` for stdout. Diagnostics and the one-line summary go to stderr, so stdout stays
clean for piped output. Without an output option the chain is compiled and only reported. The
exit code is 1 when the chain cannot be built.

The schedule grid printed by `-v` is used throughout this document. One line per row, one field
per tile:

| Text | Operation |
|---|---|
| `AD*B` | `P = (A + D) * B` |
| `R+AD*B` | the same plus the rounding constant |
| `C+AD*B` | `P = C + (A + D) * B` |
| `P+AD*B` | `P = P + (A + D) * B` |
| `I+AD*B` | `P = PCIN + (A + D) * B` |
| `P+I` | `P = P + PCIN` |
| `P+I+AD*B` | `P = P + PCIN + (A + D) * B` |
| `P`, `I`, `0` | the same operations with `B = 0`: keep P, take PCIN, clear |

Flags after the operation: `<` consume an input sample, `L` load it into the A/D delay lines,
`c` load it into the C delay line, `>` pass the input stream on to the next tile, `!` produce
an output sample.

## 3. Hardware model

This is the model the compiler works with; the RTL is the authority.

The two figures below are the RTL view of this model. They use the RTL signal names; the
compiler's names for the same things are:

| Compiler | A, D, C lines | consume | load A/D | load C | produce | bypass | rst | B |
|---|---|---|---|---|---|---|---|---|
| Figures | `PA`, `PD`, `PC` | `pi_r` | `pa_l = pd_l` | `pc_l` | `pp_l` | `cfg_omux` | `reset_seq` | `dbin` |

### 3.1 Tile row

The filter is a row of `stages` identical DSP tiles (8 by default). Every tile runs its own
program of up to `cmd_depth` instructions (32) in a loop, one instruction per `fdsp` clock.
Samples enter tile 0 and leave the last tile. Two things connect neighbouring tiles:

* the sample stream: a tile either sends its own result to the next tile, or, with the bypass
  flag, forwards the stream it receives. Bypass is how several tiles of one stage all see the
  same input samples;
* the cascade `PCIN`: the accumulator P of the tile on the left, used to add partial sums
  across tiles.

![reconf_dsp_fir: chain of tiles, sequencer and tile skew](../../../lib/dsp/reconf_dsp_fir.svg)

*The tile row. Every tile adds one register to the sample stream and one to the cascade, so
the columns of one stage run the same program one clock apart (card "One clock per tile").
The layouts of section 7 rely on this: row k of a column finds in `PCIN` the sum that row k
of the column on its left has just produced.*

### 3.2 One tile

A tile has three sample delay lines and one DSP48 slice:

* delay lines A and D, `2^addr_ad_width` samples deep (32). They feed the pre-adder, so one
  product is `(A[a] + D[d]) * B`. A symmetric tap pair costs one product. A single tap is
  written with `a = d`, which gives `2 * x * B`;
* delay line C, `2^addr_c_width` samples deep (16), added to the product without multiplying;
* coefficient B, signed `b_width` bits (18), part of the instruction;
* accumulator P. The tile output is `P >> (b_width - 1)`, so `B = 2^(b_width-2)` (65536) with
  `a = d` passes a sample unchanged. `Target.unity` is this value.

![reconf_dsp_elem: pipeline of one DSP tile](../../../lib/dsp/reconf_dsp_elem.svg)

*One tile. The delay lines are read before the load of the same instruction (section 6.3),
and a result reaches the next tile 6 clocks after its instruction issues, or 1 clock in
bypass.*

### 3.3 Operations

| `Op` | Result | Notes |
|---|---|---|
| `ADpBx` | `P = (A + D) * B` | starts a new sum |
| `RADpBx` | `P = (A + D) * B + round` | starts a sum with the rounding constant (half an output LSB); needs `ROUNDING=1` RTL, older RTL decodes it as `ADpBx` |
| `CADpBxp` | `P = C + (A + D) * B` | starts a sum with the C sample |
| `PADpBxp` | `P = P + (A + D) * B` | accumulate |
| `IADpBxp` | `P = PCIN + (A + D) * B` | continue the sum of the left tile |
| `PIp` | `P = P + PCIN` | add the sum of the left tile |
| `IPADpBxpp` | `P = P + PCIN + (A + D) * B` | UltraScale only |

With `--no-rounding` the compiler emits `ADpBx` wherever it would emit `RADpBx`.

The difference between the two families is the last line. A 7-series DSP cannot add P, PCIN
and a product in one clock, so collecting the columns of a stage costs extra cells there, and
most of the layout variety in section 7 exists for that reason.

### 3.4 Instruction flags

| Flag | Meaning |
|---|---|
| consume | take the next sample from the tile input |
| load A/D, load C | shift the consumed sample into the A and D lines, or into the C line |
| produce | P of this instruction is an output sample |
| bypass | forward the input stream to the next tile |
| rst | last instruction, the program counter wraps to row 0 |

A load takes effect after the instruction that carries it: that instruction still reads the old
contents, later rows find every older sample one address further away. `Layout` tracks this
(section 6.3).

## 4. Filter data file

A data file is ordinary Python that defines plain data. It does not import the compiler, so the
same file can be read by plotting or design scripts.

```python
FILTERS = {
    "dec2_2": dict(kind="halfband",  decim=2,  coeffs=[...], doc="..."),
    "dec3_1": dict(kind="symmetric", decim=3,  coeffs=[...]),
    "int3_81": dict(kind="nyquist",  interp=3, coeffs=[...]),
}
CONFIGS = {
    "8x":    dict(chain=["dec2_2", "dec2_1", "dec2_0"], ratio=1, doc="..."),
    "i12x":  dict(chain=["int3_59", "int2_1", "int2_2"], ratio=12),
    "short": ["dec2_1", "dec2_0"],          # a bare list is a chain with ratio 1
}
TARGET = dict(stages=8)                     # optional: defaults for fircomp.Target
```

### 4.1 Filter kinds

| `kind` | `coeffs` holds | Rate change | Products per period |
|---|---|---|---|
| `halfband` | first half of the impulse response up to and including the centre tap; every second value is zero | `decim=2` or `interp=2` | `(len + 1) // 2`: the non-zero side taps |
| `symmetric` | first half of an even-length linear-phase response | `decim=N` | `len` |
| `nyquist` | the full impulse response of an L-th band filter | `interp=L` | number of non-zero taps |

Coefficients are B values, integers in `[-2^(b_width-1), 2^(b_width-1) - 1]`.

Scaling rules that follow from the hardware model:

* **Half-band.** The centre tap is never multiplied. A decimator adds the centre sample through
  C, an interpolator copies it with `B = unity`. The centre value in the list only documents
  the scale; the side taps must be scaled so that they sum to half the full-scale centre
  (32768 for a decimator, DC gain 1). An interpolating half-band uses the same side taps times
  two (gain 2 for x2).
* **Symmetric.** Each coefficient multiplies the sum of two samples and the output is
  `P >> 17`, so DC gain 1 means the listed half sums to 65536.
* **Nyquist.** Each tap is a product with `a = d`, so 65536 is gain 1 per phase. Exactly one
  polyphase branch must be the single tap 65536 (the input sample itself); the compiler rejects
  the filter otherwise.

### 4.2 Configurations

`chain` lists stages in signal order. `ratio` is the default `fdsp / fin` for the input of the
first stage; `--fin` or `--ratio` overrides it. The convention in `fir_filters.py` is ratio 1
for decimators (the fastest input the tile clock allows) and ratio N for a xN interpolator
(the output runs at the tile clock).

`firc.py --list` prints the real rate change of every chain next to its name.

## 5. Building a chain

`compile_chain(chain, target, fdsp, fin)` does the following.

1. **Rate walk.** Start with `rate = fin`. For each stage in order, schedule it at input rate
   `rate` (section 6), then set `rate = rate / decim` or `rate * interp`. After each stage the
   output rate must not exceed `fdsp`, because a tile cannot produce more than one sample per
   clock.
2. **Tile allocation.** Each stage gets as many adjacent tiles (columns) as its strategy asks
   for. Stages are placed left to right in chain order. The sum over all stages must not exceed
   `target.stages`.
3. **Fill.** Remaining tiles on the right get the one-instruction forwarding program (consume,
   bypass, produce), which moves every sample through untouched. An empty chain is a bypass of
   the whole row.
4. **End marking.** `rst` is set on the last instruction of every tile program.

The consequence for filter design is that every stage is scheduled against its own budget, and
the budgets differ by the rate changes before it:

```
decimator:     budget = floor(fdsp * N / fin_stage)     clocks per output sample
interpolator:  budget = floor(fdsp / fin_stage)         clocks per input sample
```

A stage that runs at a low rate has a large budget and fits one tile (a plain MAC). A stage that
runs near the tile clock has a budget of 2 or 3 and must spread its products over several tiles.
So the order of stages decides the tile count:

* **Decimators: short filter first.** The first stage sees the highest rate and the smallest
  budget, so it should have the fewest products. That is possible because the signal is heavily
  oversampled there and a wide transition band is enough. The sharp filter goes last, where the
  budget is largest. `8x` at `fin = fdsp` is `dec2_2` (3 products, budget 2), `dec2_1`
  (6 products, budget 4), `dec2_0` (15 products, budget 8).
* **Interpolators: sharp filter first**, for the mirrored reason. `int2_0` runs first at the
  lowest rate; the last stage runs at half the tile clock with budget 2 and must be the shortest.
* **Beyond /256 and x256.** Eight half-bands use all eight tiles. Larger decimation replaces the
  first half-bands with one single-tile boxcar-type pre-filter (`dec4_p`, `dec8_p`, `dec16_p`).
  Larger interpolation replaces the last half-bands with one linear polyphase stage
  (`int8_lin` .. `int32_lin`).
* **Factors of 3.** `/3` stages go first in a decimator. In an interpolator the x3 polyphase
  stage goes first, where its 33 to 55 products have the most clocks.

Use `-v` to see the walk:

```
$ firc.py -c i12xS -v
stage 0: int3_47    x3  in 83.3333 MHz -> out 250 MHz  budget 12  POLY 3 col x 12 rows
stage 1: int2_1     x2  in 250 MHz -> out 500 MHz  budget 4  HSUM 2 col x 4 rows
stage 2: int2_2     x2  in 500 MHz -> out 1000 MHz  budget 2  HSUM 2 col x 2 rows
total: 7 of 8 tiles
```

## 6. Scheduling one stage

### 6.1 The Layout class

`Layout` is the one scheduling class. It is a grid of `columns` (tiles) by `rows`
(instructions of the loop), built in three steps by `Layout.schedule(stage, target, fdsp, fin)`:

1. **Budget** from the rates, as above. `rows_max = min(budget, target.cmd_depth)` is what one
   period may occupy.
2. **Plan.** A planner, selected by filter kind and direction from the `PLANNERS` table, chooses
   a strategy object with a fixed number of columns and rows.
3. **Place.** The strategy fills the grid through four primitives:

| Primitive | Effect |
|---|---|
| `op(col, row, op, b, a, d, c)` | DSP operation of a cell; checks B and the addresses against the target |
| `load(col, row, a, d, c)` | consume a sample and shift it into the selected delay lines |
| `produce(col, row)` | the cell result is an output sample |
| `bypass(col, row)` | the tile forwards its input stream |

The same class builds the forwarding filler (`Layout.forward`). Strategies contain no hardware
numbers: depth, address range, B range, the unity coefficient and the family all come from
`Target` through the `Layout`.

### 6.2 Rules common to all strategies

* All columns of a stage except the last carry `bypass` in every row, so every column receives
  the stage input. Only the last column produces.
* Every column consumes each input sample once per period. A column that does not need the
  sample still consumes it (without loading) to keep the stream moving.
* The first product of an output sample carries the rounding: through C for a decimating
  half-band, with `RADpBx` otherwise.
* Products are dealt to cells in a fixed order, so the same filter at the same rates always
  gives the same program.

### 6.3 Delay-line addresses

A strategy states addresses as delays at row 0. When a cell loads a sample, all later rows of
that column read older samples one position further, and `Layout.op` adds the number of loads
done so far in that column (`relative=True`, the default). The polyphase strategy computes
absolute addresses itself and passes `relative=False`.

Any address outside the delay line is an error (`the filter is too long for the delay lines`).
This is the limit that stops `dec5_0` (50 taps) on the default target; it compiles with
`--addr-ad-width 6`.

## 7. Layout strategies

Summary of which strategy the planner picks:

| Filter | Condition | UltraScale | 7-series |
|---|---|---|---|
| decimator | products fit one column | SCOL | SCOL |
| decimator | several columns | HSUM | DROW, HSUM, HSUM+1 or VSUM |
| half-band interpolator | fits one column | HSUM (1 column) | HSUM (1 column) |
| half-band interpolator | several columns | HSUM | VSUM or HSUM |
| Nyquist interpolator | always | POLY | POLY |
| unused tiles | | FWD | FWD |

### 7.1 Decimators: common frame

`M` is the number of products, `N` the decimation.

```
cols = ceil(M / budget)
rows = ceil(M / cols)
```

Products are dealt row by row, left to right, so the grid is filled evenly and only the last
row may be short.

**Input schedule.** The stage consumes `N` samples per period, one every `rows // N` rows
starting at row 0. If `rows < N` the stage cannot take its input in and the compiler reports
an error.

* A `symmetric` filter loads every sample into A and D. Tap pair `k` is
  `(coeff[k], a = k, d = taps - 1 - k)` in positions of the impulse response.
* A `halfband` decimator is polyphase. Of the two samples per period, the first goes to the
  C line of column 0 only. That is the centre-tap branch, and it is added by `CADpBxp` in the
  first cell with address `(a + d) // 2`. The second sample goes to A and D of every column,
  which is the filtered branch. Tap pair `k` is `(coeff[2k], a = k, d = len - 1 - k)`, counted
  in samples of that branch, so `a + d` is the same for every pair.

The last column produces in the last row.

### 7.2 SCOL: single column

*Chosen when* `cols == 1`, for both families.

A plain MAC. Row 0 starts the sum, every further row accumulates with `PADpBxp`, the last row
produces. This is the cheapest layout and what every low-rate stage gets.

```
$ firc.py -c 512x -v                       (first two stages)
GROUP0 dec4_p: SCOL 1 col x 4 rows         GROUP1 dec2_2: SCOL 1 col x 3 rows
    row | col0                                 row | col0
      0 | R+AD*B <L                              0 | C+AD*B <c
      1 | P+AD*B <L                              1 | P+AD*B <L
      2 | P+AD*B <L                              2 | P+AD*B !
      3 | P+AD*B <L!
```

`dec4_p` takes four samples per period. The half-band takes one into C and one into A/D.

### 7.3 HSUM: horizontal sum

Every column accumulates its own products downwards in P. The last row adds the columns
together along the PCIN chain: column 1 adds column 0, column 2 adds column 1, and so on, so
the last column ends with the total.

**UltraScale** (*chosen for every multi-column decimator*). The addition is folded into the
last product with `IPADpBxpp`, so no cell is lost:

```
$ firc.py -c 3x -v
GROUP0 dec3_0: HSUM 5 col x 3 rows
    row | col0       | col1         | col2         | col3         | col4
      0 | R+AD*B <L> | AD*B <L>     | AD*B <L>     | AD*B <L>     | AD*B <L
      1 | P+AD*B <L> | P+AD*B <L>   | P+AD*B <L>   | P+AD*B <L>   | P+AD*B <L
      2 | P+AD*B <L> | P+I+AD*B <L> | P+I+AD*B <L> | P+I+AD*B <L> | P+I+AD*B <L!
```

When the products run out before the last row is full, the empty cells of columns 1.. become
`P+I`, and column 0 keeps its sum with `P`.

**7-series.** The last row of columns 1.. must be `P+I` with no product. The planner uses HSUM
in two cases:

* *HSUM*, when `M % cols == 1`. The last row then holds exactly one product, which lands in
  column 0, and the rest of the row is free for `P+I` at no cost.
* *HSUM+1*, when the budget allows one more row (`rows_max > rows`). A row is appended for the
  collection.

```
$ firc.py -c 8x --family 7series -v        (stages 1 and 2)
GROUP1 dec2_1: HSUM+1 2 col x 4 rows       GROUP2 dec2_0: HSUM 2 col x 8 rows
    row | col0       | col1                    row | col0       | col1
      0 | C+AD*B <c> | AD*B <                    0 | C+AD*B <c> | AD*B <
      1 | P+AD*B >   | P+AD*B                    1 | P+AD*B >   | P+AD*B
      2 | P+AD*B <L> | P+AD*B <L                 ...
      3 | P >        | P+I !                     7 | P+AD*B >   | P+I !
```

`dec2_1` has 6 products in 2 columns: three full rows, so a fourth is added. `dec2_0` has 15
products in 2 columns: the 15th sits alone in row 7 and column 1 is free to collect.

### 7.4 DROW: dual row

*Chosen on 7-series when* `rows == 2` and the second row is not full (`M % cols != 0`).

With two rows there is no room to accumulate per column. Instead each row is summed along the
PCIN chain in a single pass (`I+AD*B`: take the sum of the left tile and add the own product),
and nothing is kept in P between rows. Because the second row is short, the last column has no
product there and adds the two rows: `P = P + PCIN`.

```
$ firc.py -c 2x --family 7series -v
GROUP0 dec2_0: DROW 8 col x 2 rows
    row | col0       | col1       | ...  | col6       | col7
      0 | C+AD*B <c> | I+AD*B <>  | ...  | I+AD*B <>  | I+AD*B <
      1 | AD*B <L>   | I+AD*B <L> | ...  | I+AD*B <L> | P+I <L!
```

15 products in 8 columns by 2 rows, and the 16th cell is the adder. This is how a 59-tap
half-band runs at the full tile clock on 7-series.

### 7.5 VSUM: vertical sum

*Chosen on 7-series when* none of the above applies: the last row is full, or holds more than
one product, and the budget has no spare row.

Rows are summed along the PCIN chain as in DROW. One extra column is appended on the right. It
holds no products and accumulates the row sums in its P: `I` in row 0 starts the output sample,
`P+I` in the other rows adds to it. The cost is one tile; the gain is that every cell of the
product columns is used.

```
$ firc.py -c 3x --family 7series -v
GROUP0 dec3_0: VSUM 6 col x 3 rows
    row | col0       | col1       | col2       | col3       | col4       | col5
      0 | R+AD*B <L> | I+AD*B <L> | I+AD*B <L> | I+AD*B <L> | I+AD*B <L> | I <
      1 | AD*B <L>   | I+AD*B <L> | I+AD*B <L> | I+AD*B <L> | I+AD*B <L> | P+I <
      2 | AD*B <L>   | I+AD*B <L> | I+AD*B <L> | I+AD*B <L> | I+AD*B <L> | P+I <!
```

The same filter on UltraScale is the 5-column HSUM of section 7.3. The sum column consumes the
samples without loading them.

### 7.6 Decimator decision order (7-series)

```
cols == 1                          -> SCOL
rows == 2 and M % cols != 0        -> DROW        free adder cell in row 1
M % cols == 1                      -> HSUM        last row free in columns 1..
rows_max > rows                    -> HSUM+1      one more row
otherwise                          -> VSUM        one more column
```

The order goes from no cost, to one clock, to one tile.

### 7.7 Half-band interpolators: common frame

An x2 half-band interpolator produces two outputs per input sample:

* the **centre phase**, which is the input sample delayed to the middle of the filter. It is
  one product with `B = unity` and `a = d = 1 + (a + d) // 2` of the tap pairs, placed in row 0
  of the last column and produced there;
* the **filtered phase**, the sum of the `M` side-tap products, produced in the last row.

So the stage needs `M + 1` cells per input sample, and the budget is `floor(fdsp / fin)` clocks.
Every column loads the new sample into A and D in row 0. Rows after row 0 therefore read with
addresses one higher.

Note that the two outputs leave in row 0 and in the last row. They are evenly spaced only when
the grid has two rows; otherwise they leave in a burst and the spacing is evened out downstream.

### 7.8 Interpolator HSUM

**Single column** (*chosen when* `M + 1 <= budget`). Row 0 is the centre phase, row 1 starts the
filtered phase with `RADpBx`, the following rows accumulate.

```
$ firc.py --chain int2_2 --ratio 4 -v
GROUP0 int2_2: HSUM 1 col x 4 rows
    row | col0
      0 | AD*B <L!          centre phase
      1 | R+AD*B            filtered phase starts
      2 | P+AD*B
      3 | P+AD*B !
```

The program has exactly `M + 1` rows on both families. When the budget is larger, the tile
finishes early and waits in row 0 for the next input sample.

**Several columns.** The filtered phase is accumulated per column and collected along PCIN in
the last row, as in the decimator HSUM. The last column is special: its P holds the centre
sample after row 0, so its row 1 must start a fresh sum instead of accumulating.

```
$ firc.py -c i12xS -v                      (stages 1 and 2, UltraScale)
GROUP1 int2_1: HSUM 2 col x 4 rows         GROUP2 int2_2: HSUM 2 col x 2 rows
    row | col0       | col1                    row | col0       | col1
      0 | R+AD*B <L> | AD*B <L!                  0 | R+AD*B <L> | AD*B <L!
      1 | P+AD*B >   | AD*B                      1 | P+AD*B >   | I+AD*B !
      2 | P+AD*B >   | P+AD*B
      3 | P+AD*B >   | P+I !
```

With two rows the fresh row is also the collecting row, so it is `I+AD*B` (PCIN plus product,
without P). That needs no three-input add.

* **UltraScale**: `cols = ceil((M + 1) / budget)`, `rows = ceil((M + 1) / cols)` (at least 2):
  every cell but the centre one can hold a product. The last row of columns 1.. is `P+I+AD*B`
  while products remain and `P+I` afterwards.
* **7-series**: the last row of columns 1.. is `P+I` only, which costs `cols - 1` cells. The
  planner sizes the grid for that:
  `h_cols = (cols - 1 + M + 1 + budget - 1) // budget`, and
  `rows = (cols - 1 + M + 1 + h_cols - 1) // h_cols`.

### 7.9 Interpolator VSUM (7-series)

Rows are summed along PCIN (`I+AD*B`). Column 0 starts each row. The last column gives the
centre phase in row 0 and receives the filtered phase from the chain.

**2 by 2.** The special case `M + 1 == 4` with budget 2 needs no collecting cell at all. Column 0
accumulates both of its products itself, and column 1 adds its own product to column 0's sum:

```
$ firc.py -c i2x8 --family 7series -v
GROUP0 int2_2: VSUM 2 col x 2 rows
    row | col0       | col1
      0 | R+AD*B <L> | AD*B <L!
      1 | P+AD*B >   | I+AD*B !
```

**Wider.** With more columns, rows 0 and 1 are both chains through the product columns. The
second-to-last column adds the two rows in row 1 (`P+I`), and the last column takes the result
with its own product:

```
$ firc.py --chain int2_1 --ratio 2 --family 7series -v
GROUP0 int2_1: VSUM 4 col x 2 rows
    row | col0       | col1       | col2       | col3
      0 | R+AD*B <L> | I+AD*B <L> | I+AD*B <L> | AD*B <L!
      1 | AD*B >     | I+AD*B >   | P+I >      | I+AD*B !
```

**Choice between VSUM and HSUM on 7-series.** HSUM loses the last row of columns 1.., VSUM
loses rows 1.. of the last column:

```
h_cols = (cols - 1   + M + 1 + budget - 1) // budget
v_cols = (budget - 1 + M + 1 + budget - 1) // budget
M + 1 == 4 and budget == 2:   h_cols = 3, v_cols = 2          (the 2 by 2 case)

VSUM if (v_cols < h_cols and v_cols > 2) or budget == 2, else HSUM
```

So a budget of 2 always gives VSUM, and otherwise VSUM is used only when it saves a tile.

### 7.10 POLY: polyphase xL interpolator

*Chosen for* every `nyquist` filter: the x3 third-band filters and the linear x8 / x16 / x32
stages. Both families get the same program, because only `ADpBx`, `RADpBx`, `PADpBxp` and
`IADpBxp` are used.

**Decomposition.** Output phase `p` of an xL interpolator is

```
y[L*n + p] = sum_k h[L*k + p] * x[n - k]
```

One phase of an L-th band filter is the single centre tap: the input sample itself. The other
phases are mirror images of each other but not symmetric in themselves, so the pre-adder cannot
pair taps. Every non-zero tap is one product with `a = d`.

**Timing.** `R` is the number of rows between two outputs and `T = L * R` the period. The last
column produces the copy at row 0 and phase `s` at row `s * R` (`s = 1 .. L-1`). The budget
allows `R` up to `rows_max // L`, which must be at least 1: the stage needs `L` clocks per input
sample. The planner first finds how many columns that largest `R` needs, and then takes the
smallest `R` that needs no more columns. A shorter period costs no tiles and leaves no rows
that only wait.

**Blocks.** A phase is one sum that travels left to right through all columns. Each column
works on it in a block of consecutive rows: the first row takes the sum over from the column on
the left with `I+AD*B`, in exactly the row in which that column finishes its block, and the
following rows accumulate with `P+AD*B`. Column 0 starts each phase with `R+AD*B`.

Blocks are laid out backwards from the last column:

* the last column gives phase `s` the rows `(s-1)*R + 1 .. s*R`, ending in the row that
  produces it. Row 0 is the copy;
* every column to the left ends its block for a phase in the row where the next column starts
  that phase, and starts it right after its previous block ended. A column other than the last
  therefore uses all `T` rows.

The planner adds columns until every phase has at least as many cells as taps. Spare cells get
`B = 0`.

**Addresses.** Because the blocks of a phase are staggered, the left columns work ahead of the
last one: at any moment different columns compute outputs that belong to different input
samples. Taps are dealt to the cells of a phase oldest sample first, in the order the chain
reaches the cells, which keeps the delays small. The address of a cell is the delay of its tap
corrected for the number of input samples loaded between that cell and the output, then all
addresses are shifted by one constant so the smallest is zero.

```
$ firc.py -c i12xS -v                      (stage 0: 47 taps, 33 products, budget 12)
GROUP0 int3_47: POLY 3 col x 12 rows
    row | col0       | col1       | col2
      0 | P+AD*B <L> | P+AD*B <L> | AD*B <L!       copy
      1 | P+AD*B >   | P+AD*B >   | I+AD*B         phase 1: last column takes over
      2 | P+AD*B >   | I+AD*B >   | P+AD*B
      3 | R+AD*B >   | P+AD*B >   | P+AD*B
      4 | P+AD*B >   | P+AD*B >   | P+AD*B !       phase 1 out
      5 | P+AD*B >   | P+AD*B >   | I+AD*B         phase 2: last column takes over
      6 | P+AD*B >   | I+AD*B >   | P+AD*B
      7 | R+AD*B >   | P+AD*B >   | P+AD*B
      8 | P+AD*B >   | P+AD*B >   | P+AD*B !       phase 2 out
      9 | P+AD*B >   | P+AD*B >   | P
     10 | P+AD*B >   | P+AD*B >   | P
     11 | P+AD*B >   | P+AD*B >   | P
```

Reading phase 2 backwards: column 2 owns rows 5..8, column 1 hands over in row 5 and owns rows
2..5 (starting with `I+AD*B` in row 2), column 0 hands over in row 2 and owns the rows before it.

For the linear stages every phase has two taps and `R = 1`, so two columns produce one output
per clock:

```
$ firc.py --chain int8_lin --ratio 8 -v
GROUP0 int8_lin: POLY 2 col x 8 rows
    row | col0       | col1
      0 | R+AD*B <L> | AD*B <L!
      1 | P+AD*B >   | I !
      2 | R+AD*B >   | I+AD*B !
      ...
```

One instruction per output sample is why x32 (x2048 in a chain) is the limit with a 32-row
program; `--depth 64` lifts it.

### 7.11 Idle rows (`--pad-idle`)

An interpolator stage often has more clocks per input sample than it has products. There are
two ways to spend the spare clocks:

* **Compact** (default). The program is as short as the products allow and loops back to row 0,
  where the tile waits for the next input sample. The spare clocks are spent waiting.
* **Padded** (`--pad-idle`). The program is stretched over the
  whole budget with rows that do nothing: `P` (keep the sum) in the half-band HSUM on
  UltraScale, zero-coefficient products in POLY. The loop then takes exactly one input period.

```
$ firc.py --chain int2_1 --ratio 64 -v            $ firc.py --chain int2_1 --ratio 64 -v --pad-idle
GROUP0 int2_1: HSUM 1 col x 7 rows                GROUP0 int2_1: HSUM 1 col x 32 rows
    row | col0                                        row | col0
      0 | AD*B <L!                                      0 | AD*B <L!
      1 | R+AD*B                                        1 | R+AD*B
      2 | P+AD*B                                        2 | P+AD*B
      ...                                               ...
      6 | P+AD*B !                                      6 | P+AD*B
                                                        7 | P
                                                        ...
                                                       31 | P !
```

Both compute the same samples. They differ in when the samples leave the tile. A compact
stage emits a result in its last row and the next one in row 0 of the following pass, back to
back, while the padded one spaces them over the input period. The next tile must be able to
hold off the second result until it has taken the first, so **the compact schedule needs RTL
built with `BACKPRESSURE=1`**. On a `BACKPRESSURE=0` build the second result overruns the
output register (`alarm_ovf`); use `--pad-idle` there.

Padding only reaches as far as the program depth. Once the budget exceeds `cmd_depth` rows the
padded program also waits in row 0, so the padded x128 and larger chains overrun on
`BACKPRESSURE=0` as well.

The option only affects interpolators, and among the half-band layouts only UltraScale HSUM:
the 7-series layouts and all decimator layouts never had idle rows.

`test_firc_rtl.py` simulates both schedules on the RTL and compares the output streams
(section 9).

### 7.12 FWD: forwarding

Unused tiles at the right end of the row run one instruction: consume, bypass, produce.

## 8. Backend and output formats

`Backend(target)` is the only place that knows bit positions. All sizes derive from `Target`.

### 8.1 Instruction word

LSB first. Widths for the default target give a 40-bit word in 5 bytes.

| Field | Width | Default bits | Content |
|---|---|---|---|
| B | `b_width` | 17:0 | coefficient, two's complement |
| ADDR_A | `addr_ad_width` | 22:18 | A delay line address |
| ADDR_D | `addr_ad_width` | 27:23 | D delay line address |
| ADDR_C | `addr_c_width` | 31:28 | C delay line address, or sub-opcode |
| FIFO | 4 | 35:32 | bit 0 load A/D, bit 1 load C, bit 2 produce, bit 3 consume |
| OMUX | 1 | 36 | bypass |
| DSPC | 2 | 38:37 | DSP opcode |
| RST | 1 | 39 | last instruction |

DSPC has two bits for seven operations, so three of them share `DSPC = 0` and are told apart by
ADDR_C, which they do not need:

| Operation | DSPC | ADDR_C |
|---|---|---|
| `ADpBx` | 0 | 0 |
| `RADpBx` | 0 | 1 |
| `PIp`, `IPADpBxpp` | 0 | 3 |
| `CADpBxp` | 1 | C address |
| `PADpBxp` | 2 | 0 |
| `IADpBxp` | 3 | 0 |

`PIp` and `IPADpBxpp` are the same code: `PIp` is the three-input add with `B = 0`. The
encoder refuses anything that would be ambiguous (`ADpBx` with a C address) or out of range.

### 8.2 Microcode image (`-o`)

Row-major: for each row 0 .. `cmd_depth - 1`, the word of every tile from tile 0, each word
big-endian in `instr_bytes` bytes. Default size 32 x 8 x 5 = 1280 bytes. This is `prog.bin`.

`--ucode-verilog` is the same image as a Verilog concatenation, row 0 first, and inside a row
the last tile in the most significant word.

### 8.3 Configuration stream (`--stream`, `--c`, `--verilog`)

The order in which the tiles shift their programs in: instruction bit planes from the MSB down
to bit 0, inside a plane rows from the last down to row 0, and one word per (bit, row) in which
bit `s` belongs to tile `s`. With up to 8 tiles a word is one byte; default length
40 x 32 = 1280 bytes.

By default the stream is RLE-compressed, `--no-encode` gives it raw:

```
0x80 | n, b0 .. b(n-1)     n literal bytes,      n = 1 .. 127
n, b                       byte b, n + 1 times,  n = 0 .. 127
```

The encoder finds a shortest encoding by dynamic programming over the suffixes and verifies its
own output by decoding it. The stream compresses well because whole bit planes are constant.

`--c` writes `static const uint8_t NAME[len] = { ... };` with `cmd_depth` bytes per line.
`--verilog` writes `wire [bits-1:0] NAME = bits'h0...;` with byte 0 in the least significant
bits and `_` every `cmd_depth` bytes.

### 8.4 Listing (`--listing`)

One block per stage (`GROUPn`) and tile (`DSPn`), one line per instruction: operation,
`[A] [D] [C]` addresses, B, load flags and mask, `consume:produce`, bypass, and the encoded
word.

### 8.5 C library of all configurations (`--c-lib`)

`--c-lib BASE` compiles every configuration of the data file that has one of the grades given
by `--grade` (section 4.2) and writes `BASE.h` and `BASE.c`, to be compiled into other
programs. It needs no `--config`; each configuration is compiled at its own default ratio for
the target given by the usual options, so the two families need two runs:

```
firc.py --c-lib fir_us --name fir_us --grade std
firc.py --c-lib fir_7s --name fir_7s --grade std,rej --family 7series
```

**Selection.** The tables have one entry per ratio. `--grade` is a list in order of
preference: with `std,rej` a ratio takes its `std` configuration if it has one and its `rej`
configuration otherwise (`3x`, `9x`, ...); with `rej` alone only the eight `rej` configurations
are written. Where one grade has two configurations of a ratio, the one that comes first in
`CONFIGS` wins. `-v` lists what was left out.

**Contents.** The generated pair is data only. With `--name firc`:

| Symbol | |
|---|---|
| `FIRC_STAGES`, `FIRC_CMD_DEPTH`, `FIRC_INSTR_WIDTH`, `FIRC_ULTRASCALE`, `FIRC_ROUNDING` | the target the programs were compiled for |
| `FIRC_STREAM_SIZE` | bytes of a decoded configuration stream (1280) |
| `firc_decimators[FIRC_DECIMATOR_COUNT]` | supported decimation ratios, sorted by ratio |
| `firc_interpolators[FIRC_INTERPOLATOR_COUNT]` | supported interpolation ratios, sorted by ratio |
| `firc_bypass` | the bypass program, if the data file has one |

The types and the code do not depend on the target or on the selection, so they are not
generated: they are `firc_generic.h` and `firc_generic.c` next to `firc.py`. The generated
header includes `firc_generic.h`. A program compiles `firc_generic.c` once, with as many
generated pairs as it needs (one per family, for example).

| `firc_generic.h` | |
|---|---|
| `enum firc_grade` | `FIRC_GRADE_STD`, `FIRC_GRADE_REJ`, `FIRC_GRADE_FLAT` |
| `struct firc_filter` | a table entry |
| `firc_find(table, count, ratio)` | entry of a ratio, `NULL` if not supported |
| `firc_decode(filter, out, out_size)` | decodes the stream of an entry; returns the bytes written (`*_STREAM_SIZE` of its table), or -1 if `out` is too small or the data is damaged |

```c
struct firc_filter {
    uint16_t ratio;        /* decimation or interpolation ratio, 1 for the bypass */
    uint16_t clk_ratio;    /* tile clock / input sample rate the program is compiled for */
    uint8_t grade;         /* enum firc_grade */
    uint8_t tiles;         /* DSP tiles the program uses */
    uint16_t size;         /* bytes in data */
    const uint8_t *data;   /* RLE-compressed configuration stream */
    const char *name;      /* configuration name */
};

uint8_t stream[FIRC_STREAM_SIZE];
const struct firc_filter *f = firc_find(firc_decimators, FIRC_DECIMATOR_COUNT, 6);

if (f && firc_decode(f, stream, sizeof stream) == FIRC_STREAM_SIZE)
    /* shift stream[] into the filter */;
```

`data` is the stream of section 8.3 in its RLE form, the same bytes `--c` writes for one
configuration. The generator is `fircomp/cgen.py`.

## 9. Testing

```
test_firc_rtl.py                   all interpolator configurations, about 5 minutes on 32 cores
```

`test_firc_rtl.py` checks the compact interpolator schedules (section 7.11) on the RTL; it needs
iverilog. The RTL is read from this repository; `--rtl DIR` or `USDR_FPGA_DIR` selects another
usdr-fpga tree. For every interpolator program that differs between the padded and the
compact schedule, both are loaded into the real `reconf_dsp_fir` RTL in one iverilog
simulation and fed the same samples. The output streams are aligned (the start-up differs by a
constant number of samples) and must then be identical sample by sample. Each program runs in
three traffic modes on `BACKPRESSURE=1`: input paced at `fdsp / fin`, input always valid, and
random input gaps with random sink stalls. `--modes nobp` adds a paced run on `BACKPRESSURE=0`,
where the compact schedules are expected to raise `alarm_ovf`.

## 10. Extending the compiler

**A new filter or chain** is an entry in the data file. Nothing else changes.

**A new target** is a set of `Target` fields: command line options, or a `TARGET` dict in the
data file for a project-wide default.

**A new strategy** is a subclass of `Strategy` in `fircomp/layout.py` with `cols`, `rows` and
`place(lay)`, plus a planner that returns it. Decimator variants subclass `DecimStrategy` and
only define the operation of a product cell (`tap_op`), of an empty cell (`idle_cell`) and, if
they add a column, `sum_cell`. A new filter kind or direction is one more entry in `PLANNERS`.
Use only the `Layout` primitives and `lay.target`, so the strategy stays independent of the
hardware numbers.

**A new output format** is a method of `Backend` and an option in `firc.py`.

## 11. Behaviour kept for compatibility

These points are kept so that the microcode of the existing configurations does not change.
Each is a candidate for a later, deliberate change.

* **RST placement.** `rst` is set on the last instruction and on every unused row after it,
  except the very last row of the tile. A program that fills all rows carries no `rst`.
* **Rates are doubles.** The budget is `floor(fdsp / fin)` in floating point and the rate walk
  multiplies and divides in chain order. Use `--ratio` with
  integer ratios where possible; a rate that is not exactly representable can land one clock
  short of the intended budget.
* **Column count from the unclamped budget.** The decimator planner computes `cols` from the
  budget, not from `rows_max`. A single-column filter with more products than the program depth
  is rejected instead of being split.
* **Configuration names.** `18x`, `48x` and `96x` are historical names: their chains are /12,
  /24 and /48. `--list` shows the real rate change.

Also note:

* With more than 8 tiles a configuration stream word takes `ceil(stages / 8)` bytes, LSB first.
  This has to be matched to the RTL loader.
