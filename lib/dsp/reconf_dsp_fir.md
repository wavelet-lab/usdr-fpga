# reconf_dsp_fir: reconfigurable DSP48 FIR engine

Theory of operation, microcode ISA, filter layouts, filter grouping and bypass for
`reconf_dsp_fir` (the "FIR gearbox" used for RX decimation and TX interpolation).

| Source | Role |
|---|---|
| `lib/dsp/reconf_dsp_fir.v` | Top: `STAGES` tiles, per-tile microcode sequencer, cascades |
| `lib/dsp/reconf_dsp_elem.v` | One tile: data delay lines, opcode decode, DSP48 per channel, output register |
| `lib/xilinx/dsp48e1_pipeline.v`, `dsp48e2_pipeline.v` | DSP48E1 (7-series) / DSP48E2 (UltraScale) wrappers with valid/stall tracking |
| `lib/mem/srl_ra.v` | SRL-based random-access shift register (delay lines and microcode store) |
| [`tools/firc/`](../../tools/firc/doc/firc.md) | Microcode compiler `firc.py`: filter data file, layout strategies, binary / C / Verilog output, tests. See [tools/firc/doc/firc.md](../../tools/firc/doc/firc.md) |
| [`fgearbox.c`](https://github.com/wavelet-lab/usdr-lib/blob/main/src/lib/ipblks/fgearbox.c) (usdr-lib) | Pre-compiled 1280-byte programs and the host loader |
| `sym/test_fir_dec.v`, `sym/test_fir_int.v` (usdr-fpga-internal, not in this repository) | Decimator / interpolator testbenches |
| `sym/reconf_dsp_fir/` | Handshake regression (`run_iverilog.sh`; `EXT_RANGE=0` tests the 16-bit build, `MULTIPLEX_BITS=n` the multiplexed one): every program × output-traffic pattern, DUT vs. free-running reference |
| `sym/reconf_dsp_fir/formal/` | Formal checks of channel multiplexing (`run_formal.sh`): delay-line addressing (`fv_mux_addr`) and per-channel accumulator feedback (`fv_mux_fb`) |

---

## 1. Concept

The engine is a linear chain of `STAGES` identical **tiles** (default 8). Each tile has:

* one DSP48 slice **per channel** (`CHANS`, e.g. I/Q × RX channels). All channels in a tile
  run the same instruction at the same time (SIMD).
* a 32-entry × 40-bit **microcode store**, run by a tiny sequencer. A tile issues at most
  one instruction per clock.
* two copies of a 32-deep sample **delay line** (`PA`, `PD`) feeding the DSP pre-adder A
  and D ports, so one multiply handles a pair of taps from a symmetric filter:
  `(x[n-a] + x[n-d]) * h`.
* an optional 16-deep delay line (`PC`) feeding the DSP C port. The decimating half-band
  filters use it to add the centre tap.

![reconf_dsp_fir: chain of tiles, sequencer and tile skew](reconf_dsp_fir.svg)

*Figure 1. The chain: tiles 0, 1 and N−1 with their sequencers, the sample stream, the
`PCOUT → PCIN` cascade and the ready chain. The cards below it show the sequencer
(instruction fetch and microcode load, §3.1 and §8) and the one-clock skew between the
columns of one filter (§4).*

Tiles are connected by three cascades (`DW` = sample width in the chain, §2.3;
`NC` = number of multiplexed channels, 1 unless `MULTIPLEX_BITS > 0`, §2.4):

```
            in_valid/in_data/in_ready
                     |
   +-----------------v-----------------+      +------------------------------+
   | tile 0                            |      | tile 1                       |
   |  seq ucode[32x40] --> decode      |      |                              |
   |  PA[32·NC] PD[32·NC] PC[16·NC]    |      |                              |
   |      \   |   /                    |      |                              |
   |     DSP48 (x CHANS) --P-----------+------> PCIN    (partial-sum cascade) |
   |       |                           |      |                              |
   |  omux ? din : P[DW+16:17]         |      |                              |
   |       +--> out_reg ---------------+------> din     (sample cascade)      | ...
   |                                   |      |                              |
   |  exe_cout_ready <-----------------+------- exe_cout_ready (ready chain)  |
   +-----------------------------------+      +------------------------------+
```

1. **Sample cascade** (`cascade_data`, AXI-Stream-like valid/ready). A tile's output is
   either its own filter result or, in **bypass** (`OMUX = 1`), the input sample it just
   consumed. This is how one filter is spread over several tiles, and how one filter's
   output feeds the next filter.
2. **Partial-sum cascade**: 48-bit DSP `PCOUT → PCIN`, used to add products across tiles
   (columns) of one filter.
3. **Ready chain** (`exe_cready`, only meaningful with `BACKPRESSURE=1`). A tile in
   bypass inherits the output-ready of the tile to its right, so all columns of one
   filter stall together on output backpressure.

The engine has no hard-wired filter. The microcode decides how many tiles a filter
uses, the rate ratio, which tiles bypass, and how partial sums are combined. One bitstream
can therefore run any decimation or interpolation that fits in 8 tiles × 32 instructions.

### 1.1 Parameters

| Parameter | Default | Meaning |
|---|---|---|
| `CHANS` | 2 | DSP slices per tile (parallel channels, same microcode) |
| `IN_WIDTH` / `OUT_WIDTH` | 16 | Sample width (the tile uses `IN_WIDTH` for both) |
| `CFG_WIDTH` | 32 | Config bus width. Each write carries `CFG_WIDTH/STAGES` bits per tile. Real designs and the compiler use `CFG_WIDTH = STAGES = 8` (1 bit per tile per write) |
| `STAGES` | 8 | Number of tiles |
| `SEQUENCER_DEEPBITS` | 5 | Microcode depth = 32 instructions |
| `BACKPRESSURE` | 0 | 1 = full output flow control (TX/interpolator). 0 = free-running, sets sticky `alarm_ovf[i]` if a result is dropped (RX/decimator) |
| `HAS_C_PORT` | 1 | Build the `PC` delay line and the C path (needed by decimating half-bands; TX builds it with 0) |
| `EXTERNAL_OMUX` | 0 | 1 = per-tile bypass comes from the `cfg_e_omux[STAGES-1:0]` port instead of the microcode bit |
| `ULTRA_SCALE` | 0 | 1 = DSP48E2; opcode slot 4 becomes `IPADpBxpp` (see §3) |
| `ROUNDING` | 1 | 1 = round half up at the `>>17` output (§2.2). 0 = truncate, as before |
| `EXT_RANGE` | 1 | Extra MSBs carried through the chain; the output is saturated to `OUT_WIDTH` (§2.3). 0 = 16-bit wrap in every tile, as before |
| `MULTIPLEX_BITS` | 0 | `NC = 2^MULTIPLEX_BITS` channels time-multiplexed on one sample stream, same microcode (§2.4). 0 = previous logic |
| `MUX_FB_WIDTH` | 36 | P bits kept in the per-channel accumulator feedback (`MULTIPLEX_BITS > 0`). Must be ≥ `IN_WIDTH + EXT_RANGE + 17` (§2.4) |

Ports added for multiplexing (`MUX_CW = max(MULTIPLEX_BITS, 1)` bits, unused when
`MULTIPLEX_BITS = 0`):

| Port | Dir | Meaning |
|---|---|---|
| `in_channel` | in | Channel of the sample on `in_data`. It must count 0, 1 … NC−1, 0 … from reset. The engine derives the channel from the sample order and does not use this port; it is only checked in simulation (`SYM`) |
| `out_channel` | out | Channel of the sample on `out_data` |

How the real designs instantiate it:

| Instance | CHANS | BACKPRESSURE | HAS_C_PORT | Used for |
|---|---|---|---|---|
| `hw/usdr/usdr_rx_chain.v`, `hw/xsdr/app_xsdr.v` (rx) | 2·RX_CHANS | 0 | 1 | decimation |
| `hw/usdr/usdr_tx_chain.v`, `hw/xsdr/app_xsdr.v` (tx) | 2·TX_CHANS | 1 | 0 | interpolation |
| `sym/test_fir_dec.v`, `sym/test_fir_int.v` | 1 | 1 | 1 | simulation |

---

## 2. Datapath and number format

![reconf_dsp_elem: pipeline of one DSP tile](reconf_dsp_elem.svg)

*Figure 2. One tile (`reconf_dsp_elem`), drawn for `MULTIPLEX_BITS = 0`. Registers sit on the
stage boundaries; the numbers count clock edges after the instruction issues (6 through the
DSP, 1 through the bypass). The figure uses the port names of `reconf_dsp_elem`; they map to
the microcode fields of §3.1 as follows:*

| Figure | `faa` | `fad` | `fac` | `pa_l = pd_l` | `pc_l` | `pp_l` | `pi_r` | `cfg_omux` | `cmd` | `reset_seq` | `dbin` |
|---|---|---|---|---|---|---|---|---|---|---|---|
| §3.1 | `ADDR_A` | `ADDR_D` | `ADDR_C` | `PADL` | `PCL` | `PPL` | `PIR` | `OMUX` | `DSPC` | `RST` | `B` |

| DSP port | Source | Format |
|---|---|---|
| A (30 b) | `PA[addr_a]` | 16-bit sample, sign-extended |
| D (25/27 b) | `PD[addr_d]` | 16-bit sample, sign-extended |
| B (18 b) | the instruction's 18-bit immediate | signed coefficient, **Q1.17** (`h · 2^17`, range −131072…131071) |
| C (48 b) | `PC[addr_c]` (delayed to line up with the instruction) | `x · 2^16`, i.e. **0.5·x** on the output scale |
| PCIN | P of the tile to the left | 48-bit partial sum |

* Pre-adder: `INMODE = D + A` for all multiply ops. A pair of symmetric taps costs one
  multiply.
* Output: `P[32:17]`, so `y = P >> 17`. With `ROUNDING=1` and a rounding program, one
  `2^16` (0.5 output LSB) is added per output, which turns the shift into round half up
  (§2.2). Otherwise it truncates. With `EXT_RANGE=0` there is **no saturation**: P bits
  above 32 are dropped and an over-range result wraps. With `EXT_RANGE=1` (default) the
  output is `P[33:17]`, the chain carries 17-bit samples and only the engine output is
  saturated to 16 bits (§2.3).
* DSP pipeline: 4 register stages (A2/D/B1 → AD/B2 → M/C → P). Each stage's clock
  enable follows a valid bit, so a gap in instruction issue (a bubble) leaves P unchanged.

### 2.1 Delay lines

`PA`, `PD` (32 deep) and `PC` (16 deep) are `srl_ra` shift registers with random-access
reads:

* A **load** pushes the tile's current input sample (`din_data`) into position 0 and shifts
  older samples up. `PA` and `PD` always load together (one microcode bit `PADL`), so they
  hold identical data. `PC` loads on its own (`PCL`).
* Address *k* means "the *k*-th most recent sample".
* An instruction reads its operands **before** its own load shifts the line. A later
  instruction in the same program cycle sees everything shifted by one for each load in
  between. The compiler corrects for this (+1 per earlier load), which is
  why listings show addresses like `[5],[26]` where you would expect `[4],[25]`.
* Delay lines are **not reset**. After a reload they hold old samples until enough new
  ones have shifted in, so expect a transient as long as the filter.

### 2.2 Rounding

A truncating `>>17` biases every filter stage by −0.5 LSB, and the bias adds up along a
chain (−2.5 LSB through ÷32 decimation, −1.9 LSB through ×256 interpolation). With
`ROUNDING=1` the engine adds exactly `2^16` to the one instruction that starts each
output sum:

* The C port's low 16 bits, which are always zero for C data (`C = x·2^16`), are driven
  with `0xFFFF`, and the DSP `CARRYIN` is 1 (opcode bit 14, `CARRYINSEL = 000`).
  `0xFFFF + 1 = 2^16`.
* **`CADpBxp`** (half-band decimator, column 0, instruction 0) already adds C, so it rounds
  just by setting `CARRYIN`. Half-band decimators therefore round with any program.
* **`RADpBx`** is the rounding form of `ADpBx`: `P = RND + (A+D)·B`, with Z = C, the C data
  part zeroed and `CARRYIN = 1`. It is encoded as `ADpBx` with `ADDR_C[1:0] = 1`
  (§3.2). The compiler uses it for the first product of every other output sum.
* The rounding term is added once per output, never per tap. Interpolator centre-tap
  outputs (`B = 65536` copy) are exact and are not rounded.

Compatibility. The stock compiler always emits `ADDR_C = 0` for `ADpBx`.

| Program | `ROUNDING=1` RTL | `ROUNDING=0` or older RTL |
|---|---|---|
| Compiled with `ROUNDING = True` | rounds | `RADpBx` decodes as plain `ADpBx`: truncates exactly as before |
| Compiled without rounding (older tables) | half-band decimator chains round; everything else truncates. A mixed chain (e.g. `fir3x_1` → half-bands) rounds in some stages only, so recompile it | truncates |

Result (§11.5): bias ≈ 0 instead of −0.25…−2.5 LSB. The error RMS of a single stage drops
from 0.578 to 0.287 LSB (the floor for rounding is `1/√12`).

Caveat: with `EXT_RANGE=0` (no saturation), a sum within 0.5 LSB of +32768 rounds up and
wraps to −32768. Truncation could not produce this. With `EXT_RANGE=1` it saturates.

### 2.3 Extended range (`EXT_RANGE`)

A half-band or symmetric FIR has a peak gain (sum of |h|) above 1, and a full-scale
signal with a sharp edge overshoots (Gibbs, ≈ 9 % for a square wave). With 16-bit tiles
any stage that exceeds ±32767 wraps, and the error (up to 65535 LSB) propagates through
the rest of the chain, even when the final output would have been in range.

With `EXT_RANGE = N` (default 1):

* The input is sign-extended to `DW = IN_WIDTH + N` bits. Every tile, its `PA`/`PD`/`PC`
  delay lines, the output registers and the sample cascade run at `DW` bits. Each tile
  outputs `P[DW+16:17]`, so an intermediate stage can reach 2^N × full scale.
* The DSP slices are unchanged: a 17-bit sample still fits A (30 b), D (25/27 b) and the
  pre-adder; C stays `x·2^16` with the rounding constant in the low 16 bits.
* The last tile (`SAT_WIDTH = OUT_WIDTH` on `reconf_dsp_elem`) saturates to `OUT_WIDTH` in
  front of its output register, on both the filtered and the bypass path. The output stays
  registered and the latency is unchanged.
* Microcode and tables are unaffected.
* `EXT_RANGE = 0` generates exactly the previous logic (16-bit wrap per tile, no
  saturation).

A stage that exceeds 2^N × full scale still wraps. None of the shipped chains does with
N = 1 (§11.6).

Cost (8 tiles × 4 channels): +96 SRLs (one bit per channel in each of the three delay
lines), about +150 LUTs and +190…320 flops. Timing is in §11.6.

### 2.4 Channel multiplexing (`MULTIPLEX_BITS`)

With `MULTIPLEX_BITS = M > 0`, `NC = 2^M` channels share one sample stream, interleaved
sample by sample:

```
in_data:    x0[0] x1[0] .. xNC-1[0]  x0[1] x1[1] .. xNC-1[1]  x0[2] ...
in_channel:   0     1   ..   NC-1      0     1   ..   NC-1      0   ...
```

The microcode, ISA and compiled tables are unchanged. A program compiled for an input
rate `f_in` (the aggregate rate of the stream) runs `NC` channels at `f_in / NC` each,
with the same per-channel filter. This is on top of `CHANS`: the `CHANS` DSP slices of a
tile still run in parallel (e.g. I and Q), and each of them is multiplexed `NC` ways.

How the tile does it:

* **Issue.** Every instruction is issued `NC` times in a row, once per channel (counter
  `seq_ch`). The sequencer advances to the next instruction only after the last channel,
  so one pass of an *L*-instruction program takes `L × NC` issue slots and consumes and
  produces `NC` times as many samples. Stalls stop the channel counter like any other
  issue. The output-mux select (`OMUX`) changes only at instruction boundaries.
* **Delay lines.** `PA`/`PD` become `32 × NC` deep and `PC` `16 × NC`. They are read at
  `{addr, sel}`, where `sel` is all ones for an instruction that loads and `~ch`
  otherwise. Between two loads of one channel every other channel loads exactly once, so
  the samples of all channels interleave in the line and address *k* of channel *c* is
  still that channel's *k*-th most recent sample. The per-load address advance of §2.1
  therefore works unchanged, and the reach stays 31 samples **of the same channel**. The
  offsets are computed one cycle early and registered in the top level.
* **Accumulation.** Ops that add the previous P (`PADpBxp`, `PIp`, and `PIADpBxpp` on
  UltraScale) cannot use the P register: it holds the previous channel's sum. With
  `NC > 1` they decode to variants that take the operand from C instead (§3.2). The DSP
  wrapper keeps a chain of the last `NC − 1` captured P values (shifted on every P
  capture) and loads the right one into CREG as the op enters the multiply stage:
  * tap `NC − 2` when the previous op captures P on the same edge (no bubble);
  * tap `NC − 1` when it has already been captured (a bubble in between).

  Only `P[MUX_FB_WIDTH−1:0]` is kept and sign-extended into C. Additions only carry
  upwards, so the low bits of a sum depend only on the low bits of its operands; the tile
  outputs `P[DW+16:17]`, so any width ≥ `DW + 17` (34 with the defaults) is exact for
  every program. The default 36 leaves two bits of margin. With the full 48 bits the
  feedback costs about 1000–1500 more flops at `NC = 4`, and xc7a50t-2 misses
  3.333 ns by 0.11–0.16 ns instead of ≈ 0.025 ns (§11.7).
* **Output.** Each tile counts the samples it emits; the count travels with the sample
  as its channel tag, and `out_channel` is the last tile's tag. With `BACKPRESSURE = 1`
  the output register is unchanged. With `BACKPRESSURE = 0` it is replaced by an
  `NC`-deep FIFO with registered flags and a registered head (same one-cycle latency as
  `out_reg` when empty): a tile produces its `NC` outputs in consecutive issue slots, and
  the next tile may only accept them in its own instruction slots, so a single register
  overflowed (`alarm_ovf`) on fast decimators. `alarm_ovf` now means the FIFO was full.

Constraints:

* The channel is implied by the sample order since reset. Each sample must be followed by
  the samples of the other `NC − 1` channels in order; a missing sample shifts all later
  channels. Reloading the microcode (with `rst`, §8.2) restarts at channel 0.
* The program has to fit the aggregate rate: compile it for `f_dsp / f_in` with `f_in`
  the total stream rate, as without multiplexing.
* Bypass, filter grouping and the load procedure are unchanged. A whole-engine bypass
  program passes the stream through with its channel tags.

Cost (xc7a50t, 8 tiles × `CHANS = 4`, `HAS_C_PORT = 1`, `BACKPRESSURE = 0`,
`MUX_FB_WIDTH = 36`):

| `MULTIPLEX_BITS` | Channels per DSP | LUTs | of which SRL | Flops | DSPs |
|---|---|---|---|---|---|
| 0 | 1 | 2178 | 1696 | 3988 | 32 |
| 1 | 2 | 6261 | 3040 | 6334 | 32 |
| 2 | 4 | 9930 | 5760 | 9119 | 32 |

Timing is in §11.7.

---

## 3. Microcode ISA

### 3.1 Instruction word (40 bits)

```
 39   38:37  36    35   34   33   32   31:28    27:23    22:18    17:0
+---+------+----+----+----+----+----+--------+--------+--------+-----------+
|RST| DSPC |OMUX|PIR |PPL |PCL |PADL| ADDR_C | ADDR_D | ADDR_A |  B (Q1.17)|
+---+------+----+----+----+----+----+--------+--------+--------+-----------+
```

| Field | Bits | Meaning |
|---|---|---|
| `B` | 17:0 | Coefficient immediate (signed 18 b) |
| `ADDR_A` | 22:18 | Read address in `PA` (0…31) |
| `ADDR_D` | 27:23 | Read address in `PD` (0…31) |
| `ADDR_C` | 31:28 | Read address in `PC` (0…15). Also an opcode extension (see 3.2) |
| `PADL` | 32 | Load input sample into `PA` and `PD` |
| `PCL` | 33 | Load input sample into `PC` |
| `PPL` | 34 | **Produce**: this instruction's P result becomes the tile output (tagged through the DSP pipeline) |
| `PIR` | 35 | **Consume**: wait for `din_valid` and pop one input sample (`din_ready`). The sample is stored only if `PADL`/`PCL` is set |
| `OMUX` | 36 | **Bypass**: the tile output is the consumed input sample, not P (see §6) |
| `DSPC` | 38:37 | DSP opcode, 2 bits |
| `RST` | 39 | Last instruction: the PC wraps to 0 after this fetch |

Sequencer: `PC → SRL read → instruction register → execute`. The PC advances only when
the current instruction issues (`exe_ready`). `RST` is checked at fetch, so a program of
*L* instructions runs as a loop of exactly *L* issue slots. Each tile has its own loop
length, and different filters in the chain can use different lengths.
The sequencer is drawn in Figure 1 (card *Sequencer*).

Issue condition (`reconf_dsp_elem`):

```
exe_ready = (!PIR || din_valid) && exe_cout_ready
exe_cout_ready = BACKPRESSURE ? (OMUX && !last_tile ? cout_ready_of_right_tile
                                                    : (!out_valid_pending || out_ready))
                              : 1
```

Instructions without `PIR` never wait for input. Instructions with `PIR` stall until a
sample is present.

### 3.2 Opcodes

The element decodes a 3-bit opcode index `{dspex, DSPC}`. The microcode has only 2 bits
of `DSPC`, so index 4 is squeezed in: `dspex = (DSPC == 0) && (ADDR_C[1:0] == 3)`.
With `ROUNDING=1` the element also decodes `RADpBx` from `DSPC == 0 && ADDR_C[1:0] == 1`
into its own flop (`rnd_s0`), which overlays Z = C and `CARRYIN` on the `ADpBx` decode
and zeroes the C data.

| Idx | RTL name | Operation | OPMODE Z/Y/X, INMODE | Loads A/D regs | Uses C | In 40-bit ucode | Compiler op (`fircomp/ir.py`) |
|---|---|---|---|---|---|---|---|
| 0 | `ADpBx` | `P = (A+D)·B` | 0 / M / M, D+A | yes | – | `DSPC=0`, `ADDR_C[1:0]` = 0 or 2 | `ADpBx` |
| 0 + rnd | `RADpBx` (`ROUNDING=1`) | `P = RND + (A+D)·B`, RND = `2^16` | C (data 0, low bits `0xFFFF`) / M / M, `CARRYIN=1` | yes | constant only | `DSPC=0`, `ADDR_C[1:0]=1` (plain `ADpBx` on older RTL) | `RADpBx` |
| 1 | `CADpBxp` | `P = C + (A+D)·B` (+ RND with `ROUNDING=1`) | C / M / M | yes | yes | `DSPC=1` | `CADpBxp` |
| 2 | `PADpBxp` | `P = P + (A+D)·B` (MAC) | P / M / M | yes | – | `DSPC=2` | `PADpBxp` |
| 3 | `IADpBxp` | `P = PCIN + (A+D)·B` | PCIN / M / M | yes | – | `DSPC=3` | `IADpBxp` (B=0: `P = PCIN`) |
| 4 (7-series) | `PIp` | `P = P + PCIN` | PCIN / 0 / P, A gated | no | – | `DSPC=0`, `ADDR_C=3` | `PIp` |
| 4 (UltraScale) | `PIADpBxpp` | `P = P + PCIN + (A+D)·B` (W = P) | W=P, PCIN / M / M | yes | – | `DSPC=0`, `ADDR_C=3` | `IPADpBxpp` |
| 5 | `ABx` | `P = A·B` | – | yes | – | **unreachable** | – |
| 6 | `CIp` | `P = PCIN + C` | – | no | yes | **unreachable** | – |
| 7 | `PCp` | `P = P + C` | – | no | yes | **unreachable** | – |

Notes:

* Slots 5–7 exist in the element's opcode table but cannot be selected from
  `reconf_dsp_fir`: `dspex` is set only when `DSPC == 0`, so the extended index is always 4.
  The compiler never emits them.
* Because of the compression, an `ADpBx` must not use `ADDR_C[1:0] == 3` (that is slot 4)
  or `ADDR_C[1:0] == 1` (that is `RADpBx`). The compiler requires `ADDR_C == 0` for
  opcodes 0 and 4 and sets `ADDR_C = 1` only for `RADpBx`.
* `RADpBx` was decoded first by remapping `exe_cmd` to spare slot 5 in `reconf_dsp_fir`.
  That added fan-out to the sequencer outputs and the command register, which drive the
  near-critical DSP CE/INMODE pins, and failed xc7a50t-2 at 3 ns. The decode is therefore
  local to the element and kept in a separate flop.
* On UltraScale, slot 4 is `PIADpBxpp` and there is no plain `PIp`. The compiler still
  emits `PIp` there with `B = 0`, `A = D = 0`, which gives `P + PCIN + 0`. Same result.
* With `MULTIPLEX_BITS > 0`, slots 2 and 4 decode to feedback variants that take the
  channel's previous P from C (the wrapper loads it, §2.4). The microcode encoding is the
  same:

  | Slot | Without multiplexing | With `MULTIPLEX_BITS > 0` |
  |---|---|---|
  | 2 `PADpBxp` | `P + (A+D)·B` (Z = P) | `C + (A+D)·B` (Z = C) |
  | 4 `PIp` (7-series) | `P + PCIN` (X = P) | `C + PCIN` (Y = C) |
  | 4 `PIADpBxpp` (UltraScale) | `P + PCIN + (A+D)·B` (W = P) | `C + PCIN + (A+D)·B` (W = C) |

* `C` reaches the C register about two pipeline stages after the instruction
  (`pc_data_d0/d1`, clocked by `m_p_svalid`), so the `C` an instruction reads lines up with
  its own multiply.

### 3.3 How the compiler uses the opcodes

| Opcode | Role in generated programs |
|---|---|
| `ADpBx` | First product of a new sum (clears P). Interpolator centre tap: `A = D = k`, `B = 65536` gives `(x+x)·2^16 >> 17 = x` |
| `RADpBx` | With `ROUNDING = True`: the one product per output that also adds the rounding constant. Non-half-band decimators: column 0, instruction 0. Interpolators: the first product of the filtered phase (HSUM: column 0 instruction 0, or the last column's instruction 1 when there is a single column; VSUM: column 0 instruction 0) |
| `CADpBxp` | Decimating half-band, column 0, instruction 0: centre tap from `PC` (0.5·x) plus the first product (and the rounding constant with `ROUNDING=1`) |
| `PADpBxp` | Accumulate within a column (column holds several taps of the same output) |
| `IADpBxp` | Add own product to the sum arriving from the left column. With B=0: pass the left sum through |
| `PIp` | Combine: own accumulated P + the left column's sum. Used for the final row of HSUM, the DROW merge, and the VSUM summing column |
| `IPADpBxpp` | UltraScale only. Merges the last product and the cross-column add into one instruction, which saves the extra row or column |
| bypass (`OMUX`, `ADpBx` with B=0) | Forwarding tiles. The DSP result is ignored |

---

## 4. Multi-tile filters: the cascade skew

Figure 1 (card *One clock per tile*) shows the timing described here.

When a filter needs more multiplies per output than one tile can issue in its time budget,
the compiler spreads it over several adjacent tiles (**columns**):

* Every column except the last runs with `OMUX = 1`. It consumes each input sample and
  forwards it through its output register to the next column, which loads it into its
  own delay lines. All columns of one filter therefore have the same sample history.
* All columns run the same program length and the same load schedule.
* The forwarding register delays each column by exactly one cycle relative to its left
  neighbour. The PCOUT→PCIN path has the matching delay, so **instruction *k* of column
  *c+1* sees in PCIN the P that instruction *k* of column *c* just produced**. Sums can
  ripple across all columns inside a single instruction row.
* The skew holds under stalls. Input stalls hit each column one cycle apart (each waits
  for the same forwarded sample). Output stalls hit all columns at once through the
  bypass ready chain.
* Only the last column of a filter has `OMUX = 0`. It issues the `PPL` (produce)
  instruction(s) that send filtered samples on to the next filter or out of the engine.

---

## 5. Filter layouts

Terms:

* `muls`: multiplies per output. For symmetric FIRs this is `len/2`. For half-bands it is
  the number of non-zero, non-centre tap pairs. The centre tap is handled separately.
* `ainstrs`: instruction slots per tile per program cycle.
  * Decimator (÷n): `floor(f_dsp · n / f_in)` per output sample, capped at 32.
  * Interpolator (×2): `floor(f_dsp / f_in)` per input sample.
* Columns ≈ `ceil(muls / ainstrs)`, plus possibly one summing column or one summing row.

| Layout | When chosen | Structure |
|---|---|---|
| `SCOL` | 1 column | One tile, all `PADpBxp` (MAC), produce on the last instruction |
| `HSUM` | `muls % cols == 1`, spare slots (7-series), or always on UltraScale | Each column accumulates locally (`ADpBx` then `PADpBxp`). On 7-series an extra last row runs `PIp` in columns 1…N−1 to ripple the totals right. On UltraScale the last product uses `IPADpBxpp` instead, so no extra row |
| `DROW` | 2 rows, `muls % cols ≠ 0` (7-series) | Two independent `IADpBxp` chains interleaved (row 0 and row 1). The last column merges them with `PIp` (P of row 0 + PCIN of row 1) |
| `VSUM` | No spare slots (7-series) | One chain per row (`IADpBxp` across columns), plus an **extra column** that sums the row chains: `IADpBxp(B=0)` then `PIp` … `PIp` + produce |

### 5.1 Decimators

* **Symmetric FIR ÷n** (e.g. `fir3x_0`, 30 taps): `n` loads per program cycle, spaced
  `instrs/n` apart. Every column loads every sample.

  ```
  ÷3, f_in = f_dsp (dec3_7s, VSUM: 5 MAC columns x 3 rows + 1 sum column)
  DSP0 00: RADpBx  [0],[29]  -14   LD_AB   omux      DSP5 00: IADpBxp 0        (row0 chain, rounded)
       01: ADpBx   [6],[25]  681   LD_AB   omux           01: PIp              (+ row1)
       02: ADpBx  [12],[21] -3528  LD_AB   omux           02: PIp      produce (+ row2)
  DSP1 00: IADpBxp [1],[28]  -61   LD_AB   omux  ...
  ```

* **Half-band ÷2**: two-phase polyphase split.
  * The first sample of each pair is loaded into `PC` only (column 0 stores it, other
    columns consume and discard it).
  * The second sample goes into `PA`/`PD`.
  * The centre tap (fixed 0.5) is added through the C port with `CADpBxp` in column 0,
    instruction 0. The other taps are odd-symmetric pairs on `PA`/`PD`, so the compiler
    halves the delay-line indices (`x // 2`).

  ```
  ÷2 HB (fir2x_1), f_in = f_dsp/2, 2 columns, HSUM:
  DSP0 00: CADpBxp  [0],[11],[5]   -48  LD_C   omux
       01: PADpBxp  [2],[9]      -1344        omux
       02: PADpBxp  [4],[7]     -10764  LD_AB  omux
       03: PADpBxp  [1],[1]          0        omux     <- filler row for HSUM
  DSP1 00: ADpBx    [1],[10]       336  (consume, no store)
       01: PADpBxp  [3],[8]       4024
       02: PADpBxp  [5],[6]      40564  LD_AB
       03: PIp                          produce        <- own P + DSP0 total
  ```

### 5.2 Interpolators (×2 half-band only)

Non-half-band interpolation raises "Not implemented".

* One input sample per program cycle (all columns load at instruction 0) and **two
  outputs**, both produced by the last column:
  * instruction 0: the centre-tap phase. `ADpBx` with `A = D` = centre index and
    `B = 65536` gives the delayed input sample unchanged.
  * last instruction: the filtered phase.
* Interpolation coefficient sets carry a ×2 gain (`*_g2`) to make up for the zero
  stuffing.
* `muls + 1` slots are budgeted, the extra one for the centre-tap slot.

```
x2 HB (fir2x_0_g2), f_in = f_dsp/2, UltraScale HSUM, 8 columns x 2 rows:
DSP0     00: RADpBx    [0],[29]      12     LD_AB  omux     (first product + rounding)
DSP1..6  00: ADpBx     [k],[29-k]    h      LD_AB  omux
DSP0..6  01: IPADpBxpp [8+k],[23-k]  h             omux     (P + PCIN + product;
                                                             DSP0 uses PADpBxp, no left neighbour)
DSP7     00: ADpBx     [15],[15]   65536    LD_AB  produce  (centre phase)
         01: IADpBxp   [15],[16]   83054           produce  (filtered phase: PCIN + product,
                                                             P still holds the centre sample)
```

---

## 6. Bypass (`OMUX`)

With `OMUX = 1`, the tile's output is the input sample it consumed in that instruction:

```
out_data  = din_data                    (registered by the tile's out_reg, +1 cycle)
out_valid = din_valid && PIR            (PPL is not needed)
```

The DSP still executes the instruction and its delay lines still load if `PADL`/`PCL` are
set. Only the output mux changes. Bypass serves five purposes:

| Use | How |
|---|---|
| **Intra-filter forwarding** | All columns of a multi-tile filter except the last (§4). The tile computes partial sums for PCOUT and passes the raw samples on |
| **Unused tiles** | The compiler fills tiles after the last filter with a 1-instruction program: `consume + OMUX + produce + RST`, i.e. a 1 sample/clk pipeline register (listing `1c00000000` + RST) |
| **Whole-engine bypass** | Configuration `bp` / host `FGBOX_BP` (`fir_data_bp`): all 8 tiles are pass-through. Decimation/interpolation = 1, latency = 8 output registers |
| **Power-on default** | The microcode SRL init values are `pos0 = PIR|OMUX`, `pos1 = PIR|OMUX|RST`, and the instruction register resets to the same. An unprogrammed engine is transparent at 1 sample/clk |
| **External control** | `EXTERNAL_OMUX = 1`: `cfg_e_omux[i]` overrides the microcode bit per tile (registered, so it is a quasi-static control) |

With `BACKPRESSURE = 1`, a bypassing tile (except the physically last) takes its
`exe_cout_ready` from the next tile, so a chain of bypassing tiles stalls as one unit on
output backpressure. A non-bypassing tile looks at its own output register.

---

## 7. Filter grouping (compiler `compile_chain`)

A **filter group** is an ordered cascade of filters mapped left to right onto the tile
chain:

```
compile_chain((F_a, F_b, F_c), target, fdsp, fin)        # target: 8 tiles

tiles:  [ F_a col0 | F_a col1 | F_b col0 | F_b col1 | F_b col2 | F_c col0 | fwd | fwd ]
rate:     f_in ----------------> f_in/n_a ---------------------> /n_b ------> /n_c
```

* Each filter gets its own layout with the sample rate **at its input**
  (the output rate of the previous filter). Its time budget (clocks per input sample) therefore grows as the
  rate falls. Later decimation stages can use more instructions per tile and fewer tiles.
* The last tile of each filter (`OMUX = 0`, `PPL`) feeds the first tile of the next
  filter through the ordinary sample cascade. Filters are rate-decoupled by valid/ready:
  each runs its own loop length.
* Checks: total tiles ≤ `STAGES`, and every intermediate rate ≤ `f_dsp`.
* Leftover tiles become bypass.
* Ordering convention:
  * Decimators run the cheap, wide filters first at the high rate and the sharp, long
    half-band (`fir2x_d59`, 59 taps) last at the lowest rate.
  * Interpolators do the reverse: the sharp filter first, at the lowest rate.

Configurations of the data file `tools/firc/fir_filters.py` (`firc.py --list` prints all of
them; the chains are given here by their coefficient sets):

| Configuration | Chain (first → last) | Total |
|---|---|---|
| `2x` | `fir2x_d59` (HB) | ÷2 |
| `3x` / `5x` | `fir3x_48` / `fir5x_80` (symmetric, STEP layout: [firc.md](../../tools/firc/doc/firc.md) §7.13) | ÷3 / ÷5 |
| `4x` | `fir2x_1` → `fir2x_d59` | ÷4 |
| `8x` | `fir2x_2` → `fir2x_1` → `fir2x_d59` | ÷8 |
| `16x`…`128x` | `fir2x_2`×k → `fir2x_1` → `fir2x_d59` | ÷16…÷128 |
| `256x` | `fir2x_3` → `fir2x_2`×5 → `fir2x_1` → `fir2x_d59` | ÷256 |
| `6x` | `fir3x_0` → `fir2x_d59` | ÷6 |
| `12x` | `fir3x_1` → HB chain | ÷12 |
| `24x`, `48x`, `96x` | `fir3x_2` → HB chain | ÷24, ÷48, ÷96 |
| `i2x` | `fir2x_i59` (unity gain, 95 dB) | ×2 |
| `i4x` | `fir2x_i59` → `fir2x_1_g2` | ×4 |
| `i8x`…`i128x` | `fir2x_i59` → `fir2x_1_g2` → `fir2x_2_g2`×k | ×8…×128 |
| `i256x` | … → `fir2x_4_g2` (3-tap) | ×256 |
| `bp` | none (all tiles forward) | bypass |

The shipped host tables (`fgearbox.c`) are named `fir_data_{dec,int}N_clkr2[_us|_S]`:
`clkr2` means compiled with `f_dsp / f_in = 2`, `_us` for UltraScale, `_S` for a variant
filter set.

---

## 8. Loading the microcode

### 8.1 Stream format

The load path of one tile's store is drawn in Figure 1 (card *Sequencer*).

Writing the store is bit-serial and transposed:

* Each `cfg_valid` write carries `CFG_WIDTH/STAGES` bits per tile. With
  `CFG_WIDTH = STAGES = 8`, bit *s* of the byte goes to tile *s*.
* Each tile's microcode SRL rotates on every write:
  `pos0 ← {pos31[38:0], new_bit}`, all others shift up.
* After 40 × 32 = **1280 writes**, every 40-bit word is in place.

Order generated by the compiler (and expected by the RTL):

```
for bit  = 39 downto 0:          # MSB first
  for instr = 31 downto 0:       # last instruction first
    byte = { tile7.ucode[instr][bit], ..., tile0.ucode[instr][bit] }
```

Unused instruction slots are 0. The compiler sets `RST` on each tile's last valid
instruction at dump time. **The hex shown in the human-readable listing does not include
RST.**

### 8.2 Load procedure

1. Hold the engine in `rst`. Loading shifts the microcode under the sequencer, so without
   reset it would run garbage.
2. Write the 1280 bytes (`cfg_valid` one cycle per byte).
3. Release `rst`. This resets every tile's PC to 0 and its instruction register to the
   bypass `CMD_DUMMY`.

On hardware (`xsdr_ctrl.c: _xsdr_update_fe_dsp`), the host asserts
`IGPO_DSPCHAIN_{RX,TX}_RST`, calls `fgearbox_load_fir_ex` / `fgearbox_load_fir_i_ex`
(one 32-bit GPO write `bank<<24 | byte` per byte, `IGPO_DSPCHAIN_{RX,TX}_PRG`), then
releases the reset. The bytes cross into the DSP clock domain through an AXI-S CDC.

In simulation, `load_tx_ucode` in both testbenches walks `rdump[8*i +: 8]` for
i = 0…1279 while `rst = 1`.

The compiler also prints a run-length-encoded copy (`comp_fir_data`):
* header bit 7 = 1: copy the next `len` bytes;
* header bit 7 = 0: repeat the next byte `len+1` times.

The host does not use it. It loads the uncompressed tables.

---

## 9. Using the compiler

`tools/firc/firc.py` takes the chain, the rates and the target from the command line and the
filters from a data file (`tools/firc/fir_filters.py`):

```
tools/firc/firc.py --list
tools/firc/firc.py -c 8x --ratio 2 --family 7series --c fir.h --verilog fir.vh -v
```

All options, the data file format and every layout strategy are in
[tools/firc/doc/firc.md](../../tools/firc/doc/firc.md). With `--pad-idle`, interpolator
programs are padded with idle rows up to the clock budget, as in the shipped host tables;
without it they have no idle rows and need `BACKPRESSURE=1` RTL.

Picking a TB program: `test_fir_dec.v` selects `rdump = rdump_dec_4` (7-series), and its
`_us` variants need `.ULTRA_SCALE(1)`. `test_fir_int.v` selects `rdump_int_x64`. The
interpolator TB toggles `dac_dsp_ready` with duty cycles 1/2, 2/5, 1/4 and 1/8 to
exercise backpressure. `$finish` on "BUFFER VIOLATION" flags a ready-chain bug.

---

## 10. Limits and known issues

| Item | Detail |
|---|---|
| Program length | ≤ 32 instructions per tile (`MAX_I_FIFO`) |
| Delay line reach | `ADDR_A/D` are 5 bits, so the maximum delay is **31 samples**, including the per-load advance. `ADDR_C` is 4 bits (16 samples), which limits the half-band centre index to 15 |
| C-port alignment with `BACKPRESSURE=0` (RTL, §11.2) — **fixed** (574eb7a) | `pc_data_d1` only advanced in issue cycles, but with `BACKPRESSURE=0` the DSP pipeline advances every clock. If an instruction that uses C was followed by a stall, the C register was never updated and the half-band centre tap disappeared: DC −6 dB, no alias rejection, for decimators whose input has gaps |
| UltraScale 2-row interpolator layout (compiler, §11.3) — **fixed** | UltraScale HSUM: when a filter has exactly 2 rows, the last column's second instruction accumulated its own P, which still holds the centre-phase output. The `int4/32/64/128_clkr2_us` tables built before the fix are broken (DC −6…−10 dB, image rejection < 0 dB), and the host loads `int32_clkr2_us` on UltraScale. Use regenerated tables |
| Address wrap (dec5 / dec10) — **compiler now rejects it** | The compiler used to mask addresses to the field width without a range check. The oldest tap of a symmetric filter is at index `len−1` (plus load advance), so a plain symmetric FIR longer than **32 taps**, or a half-band longer than about 63 taps (indices are halved), aliased to wrong taps. `fir5x_0` (50 taps, used by `÷5` and `÷10`) needs `ADDR_D` up to 49; the old `fir_data_dec5_clkr2` / `fir_data_dec10_clkr2_us` tables had alias rejection of only 11 / 13 dB (§11.4). It now raises an error for `ADDR_A/D` > 31 or `ADDR_C` > 15, so `5x` does not compile for the standard target (the `fir5x_0` coefficients are kept), and the host library no longer has ÷5 / ÷10 tables (`FGBOX_X5` / `FGBOX_X10` return `-EINVAL`; LSDR no longer selects ÷5). All other shipped tables compile unchanged. A ÷5 needs a filter of ≤ 32 taps or deeper delay lines. *Update:* `firc.py` now schedules such filters with the STEP layout (tiles load only part of the input phases; firc.md §7.13), so a long ÷5 compiles for the standard target and is bit-exact in RTL simulation. `5x` is now the 80-tap `fir5x_80` (gain 1, ±40 % passband, 88.5 dB), and `10x` / `20x` chains exist (`fir5x_0` 50 taps / `fir5x_1` 30 taps → half-bands, gain 1, ≥ 90.7 dB); the host tables have not been regenerated |
| Coefficient range | `B` must be in −131072…131071.m The compiler raises on overflow |
| Rounding / overflow | Round half up with `ROUNDING=1` and a rounding program, otherwise truncating `>>17`. `EXT_RANGE=1` (default): 17-bit chain, output saturated to 16 bits (§2.3). `EXT_RANGE=0`: 16-bit wrap in every tile, no saturation |
| Unreachable opcodes | `ABx`, `CIp`, `PCp` (§3.2) |
| Channel multiplexing (§2.4) | Channel = sample order since reset; `in_channel` is not used by the hardware. Per-channel delay reach stays 31 samples. `MUX_FB_WIDTH` below `IN_WIDTH + EXT_RANGE + 17` gives wrong results. On xc7a50t-2 @ 3.333 ns `MULTIPLEX_BITS = 1/2` misses timing by ≈ 25 ps (§11.7) |
| Load masks | A and D always load together. An A-only or D-only load is not encodable |
| Interpolation | Only ×2 half-band layouts are implemented |
| RLE round-trip — **fixed** | The old RLE encoder failed to round-trip (dropped the last byte after a trailing literal run, 1280 → 1279 on every decimator table; broke on 129-byte repeats and on literal runs ≥ 128). Replaced with a minimal-size encoder (`rle_encode` in `fircomp/backend.py`). The host still loads uncompressed tables |
| Testbench self-check | Both TBs compare outputs with `ocnt − 68` (a leftover ramp check), so with the sine stimulus `FAIL` is not meaningful. Check the waveform or log by eye |
| Reload transient | Delay lines are not cleared on reset (§2.1) |
| Uninitialised pipeline regs | `dsp_cmd_s0`, `pc_data_s0/d0/d1`, `pb_data_s0` have no reset or init value. Harmless on hardware (flops power up 0), but in simulation the first issued instruction carries `x` |
| `fir2x_0c` stopband — **fixed** | The 55-tap cut half-band was `fir2x_0` with the outer pair removed: −78.8 dB stopband and side taps summing to 32763. Redesigned (minimax, exact DC): −89.0 dB. Only `int2_clkr2_S` uses it; regenerate that table |

---

## 11. Simulation results

Harness (`tb_fir_meas.v` plus Python, kept outside the repo):

* It loads any 1280-byte program and drives impulses at every input phase.
* From the output it rebuilds the program's equivalent impulse response.
* It checks the output **bit-exactly** against an integer model of the coefficient chain:
  integer convolution, `>>17` (floor, or `(z + 2^16) >> 17` for rounding programs),
  16-bit wrap per stage, and a brute-forced decimation phase per stage. Model and RTL
  output are aligned by cross-correlation; interpolator latency reaches −765 output
  samples at ×256.
* For the rounding work (§11.5) it also drives random input (±12000) and measures the
  output error mean (bias) and RMS against a floating-point model of the same chain.

All shipped `fgearbox.c` tables were run. Figures below are for the "clean" configuration
(`BACKPRESSURE=1`, decimators fed one sample every 2 clocks, interpolators with
`HAS_C_PORT=0` as on TX). "Alias" is the worst attenuation, relative to DC, of the bands
that fold into the low-rate band of ±40 % (±30 %) of f_low. The impulse amplitude
(32767) puts the measurement floor at ≈ 53–75 dB, depending on response length.

### 11.1 Shipped tables

| Table | DC (dB) | Alias 30 % / 40 % (dB) | Bit-exact vs. the filter chain |
|---|---|---|---|
| dec2 | 0.00 | 66.8 / 66.8 | ✔ `fir2x_0` |
| dec3 | −2.50 | 77.5 / **37.1** | ✔ `fir3x_0` (narrow design: −3 dB at 0.37·f_low, 4.9 dB droop at 40 %) |
| dec4_S / dec4_us / dec4_clkr8_3 | −0.02 / −0.01 / −0.01 | 62–63 | ✔ `4xS` / `4x` / `4x` |
| **dec5** | +1.93 | **11.1** | ✘ 79 mismatches (address wrap) |
| dec6 | −2.54 | 66.0 / 64.6 | ✔ `fir3x_1 → fir2x_0` |
| dec8 | −0.04 | 60.7 | ✔ `8x` |
| **dec10_us** | +1.90 | **13.3** | ✘ 466 mismatches (address wrap) |
| dec12 / dec24 | −2.59 / −2.70 | 58.7 / 53.3 | ✔ `12x` / `24x` |
| dec16 / dec32 | −0.09 / −0.19 | 57.6 / 52.9 | ✔ `16x` / `32x` |
| int2_S / int4_S / int8 / int16 | 0.00 | 70.8 / 69.3–47.4 / 72.7 / 70.4 | ✔ `2xS` / `4xS` / `8x` / `16x` |
| int32 / int64 / int128 / int256 | −0.01…−0.02 | 70.8–74.8 | ✔ `32x` / `64x` / `128x` / `256x` |
| **int4_us / int32_us / int64_us / int128_us** (before the compiler fix) | **−6.0 / −10.2 / −10.2 / −10.6** | **−1.4 / −6.9 / −6.9 / −7.6** | ✘ (§11.3) |
| int4_us / int32_us / int64_us / int128_us (after the fix) | as 7-series | as 7-series | ✔ `4x` / `32x` / `64x` / `128x`, output identical to the 7-series tables |

* An earlier run reported mismatches for int32…int256 and concluded they used older
  coefficients. That was a harness alignment error (the search window did not reach the
  real latency). They are bit-exact with the current coefficients.
* `int2_S` above is the table with the old `fir2x_0c`. Regenerated with the redesigned
  filter it is bit-exact on 7-series and UltraScale.
* The ÷3 family (dec3/6/12/24) has −2.5 dB DC gain. That comes from the `fir3x_*`
  coefficient scaling, not from the hardware. The `3x` configuration of `firc.py` now uses
  the 48-tap `fir3x_48` instead of `fir3x_0`: DC gain 1, ±40 % passband within
  +0.40 / −0.42 dB, 90.3 dB rejection above 0.6 of the output rate, 8 tiles at f_in = f_dsp (one table for both
  families). The ÷3 chains of `firc.py` (`6x` … `96x`) now start with redesigned gain-1 filters
  (`fir3x_0` 28 taps, `fir3x_1` 18, `fir3x_2` 12) and have gain 1, a flat passband and 90.7 dB
  rejection everywhere above 0.6 of the output rate; `48x` / `96x` are now real ÷48 / ÷96. The shipped `fir_data_dec3/6/12/24/48_clkr2`
  tables measured above are still the old ones (dec6 was built from `6xS`, dec48 equals dec24).
* Every 7-series table also runs bit-identically on `ULTRA_SCALE=1`. The compatibility
  claim of §3.2 holds.
* With output backpressure (random `out_ready` 50 % / 30 %), the output is bit-identical
  to the full-rate run.
* The uSDR RX case (`BACKPRESSURE=0`, input every clock) gives identical results and no
  drops for all `clkr2` decimators. `dec4_clkr8_3` cannot keep up at that rate: tile 3
  sets `alarm_ovf` and 20 % of outputs are lost.

### 11.2 RTL bug: C path with `BACKPRESSURE=0`

`reconf_dsp_elem.v`:

```verilog
always @(posedge clk) begin
  if (wait_data_n) begin
    if (dsp_p_svalid[0]) pc_data_d0 <= pf_data;
    if (dsp_p_svalid[1]) pc_data_d1 <= pc_data_d0;   // svalid[1] = cycle after an issue
  end
end
```

* With `BACKPRESSURE=1` the DSP pipeline only moves on issue, so this is correct.
* With `BACKPRESSURE=0` (`NO_STALL`) the pipeline moves every clock. When an issue is
  followed by a stall cycle, `svalid[1]` and `wait_data_n` are never high together, so
  `pc_data_d1` (and the C register) keeps its power-up value forever.
* Measured with power-up-zero flops, input every 2 clocks:

  | | dec2 | dec4_S | dec4_us | dec8 | dec16 | dec32 |
  |---|---|---|---|---|---|---|
  | DC (dB) | −6.03 | −6.04 | −6.04 | −6.07 | −6.12 | −6.22 |
  | Alias rejection | none | none | none | none | none | none |

* ÷3/5/6/12/24/10 are unaffected: either the C instruction is followed by a non-waiting
  instruction, or the program uses no C.
* With the fix below, all affected tables become bit-identical to the `BACKPRESSURE=1`
  result. Applied in 574eb7a; OOC timing still met on xc7a50t-2 @ 3 ns and
  xcau15p-2 / xcau20p-1 @ 2 ns:

  ```verilog
  if (wait_data_n && dsp_p_svalid[0])
      pc_data_d0 <= pf_data;
  if ((wait_data_n || !BACKPRESSURE) && dsp_p_svalid[1])
      pc_data_d1 <= pc_data_d0;
  ```

* Where it matters: RX instances use `BACKPRESSURE=0`. uSDR feeds one sample per clock,
  so it is not affected. Any RX path whose `in_valid` has gaps (e.g. LMS7 LML in SISO-DDR
  "skip" mode on XSDR) is.

### 11.3 Compiler bug: UltraScale interpolator with 2 rows

Shipped `int4_clkr2_us`, second filter, last column:

```
DSP7 00: ADpBx  a=6 d=6 B=65536  produce   P = centre-phase output
     01: slot4 (PIp/IPADpBxpp) B=0 produce P = P + PCIN   <- P still holds the centre sample
```

* In the UltraScale HSUM branch of the interpolator layout, a 2-row program took the
  "last row" case before the "last column, row 1 → fresh `ADpBx`" case, so the last column
  accumulates instead of restarting.
* 7-series does not hit this because it forces VSUM when `instrs == 2`.
* Patching that one instruction to `IADpBxp` (`P = PCIN + (A+D)·B`) in each `_us` table:
  * `int4_us` becomes bit-exact with `fir2x_0_g2 → fir2x_1_g2` (71 dB);
  * `int32/64/128_us` become **bit-identical to the 7-series tables**.
* Compiler fix: in the last column of a 2-row UltraScale HSUM program, row 1 is `IADpBxp`
  (`P = PCIN + (A+D)·B`) instead of `IPADpBxpp` / `PIp`. Before the fix the compiler
  reproduced the shipped `_us` tables byte for byte; the fix changes 4 bytes in each, gives
  the same tables as the hand patch above, and leaves 7-series tables unchanged.
* Until the regenerated tables are deployed, the 7-series `int32_clkr2` table also works
  on UltraScale (verified bit-exact on `ULTRA_SCALE=1`).

### 11.4 Address wrap (dec5 / dec10)

Measured ÷5 taps versus ideal `fir5x_0` (×32767): delays 0–17 hold the ideal front taps
plus the folded back taps. Delays 28–49 are zero, because a 32-deep delay line cannot
reach them. The response spans 32 samples instead of 50.

### 11.5 Rounding (`ROUNDING=1`)

33 configurations, random input, each run with rounding and stock programs on the
rounding RTL and the previous RTL:

* 7-series: ÷2 (f_dsp/f_in = 1, 2, 4), ÷3 (1, 2), ÷4 (S), ÷8, ÷12, ÷16, ÷32;
  ×2 (2, 4, 8), ×2 S, ×4 S, ×8, ×16, ×32, ×128, ×256.
* UltraScale: ÷2 (1, 2), ÷3, ÷4, ÷8, ÷16; ×2 (2, 4), ×2 S, ×4, ×8, ×32, ×64, ×128.
* 7-series ×2 at f_dsp/f_in = 2 and ×4 at 4 do not fit in 8 tiles;
  the `_S` variants are used there.

| Program | Rounding RTL | Previous RTL |
|---|---|---|
| rounding | bit-exact vs. rounding model, all 33 | bit-exact vs. truncating model, all 33 |
| stock | half-band decimator chains: rounding model; ×12 (mixed): neither model; all others: truncating model | truncating model |

Error against the floating-point chain (rounding program on rounding RTL vs. today):

| Chain | Bias (LSB) | RMS (LSB) |
|---|---|---|
| ÷2, ÷3 (one stage) | −0.50 → −0.01 | 0.578 → 0.287 |
| ÷4 / ÷8 / ÷12 | −0.98 / −1.49 / −1.50 → ≈ 0 | 1.04 / 1.53 / 1.55 → 0.35 / 0.38 / 0.38 |
| ÷16 / ÷32 | −2.00 / −2.49 → ≈ 0 | 2.04 / 2.52 → 0.39 / 0.39 |
| ×2 | −0.25 → 0.00 | 0.405 → 0.207 |
| ×4 / ×8 / ×16 | −0.50 / −0.74 / −0.99 → ≈ 0 | 0.65 / 0.88 / 1.13 → 0.28 / 0.34 / 0.39 |
| ×32 / ×64 / ×128 | −1.26 / −1.52 / −1.77 → ≈ 0 | 1.40 / 1.66 / 1.91 → 0.44 / 0.46 / 0.50 |

Regression: `sym/reconf_dsp_fir` handshake regression 120/120 pass.

OOC timing (Vivado 2025.1; `CHANS=4`, 8 stages, `HAS_C_PORT=1`, `BACKPRESSURE=0`):

| Part | Period | WNS before | WNS with rounding | LUTs |
|---|---|---|---|---|
| xc7a50tcpg236-2 | 3 ns | +0.051 | +0.048 | 2029 → 2041 |
| xcau15p-ffvb676-2-i | 2 ns | +0.205 | +0.190 | 1996 → 2011 |
| xcau20p-ffvb676-1-e | 2 ns | +0.209 | +0.190 | 2017 → 2013 |

The new paths have slack to spare: +0.35…+0.43 ns into `CARRYIN`, +0.24 ns into the
C-data zeroing.

### 11.6 Extended range (`EXT_RANGE=1`)

Same harness, rounding programs (`fgearbox.c`), three stimuli per program: random ±12000
(no overflow), full-scale white noise ±32767, and a ±32000 square wave inside the
passband (≈ 9 % Gibbs overshoot). Models: `EXT_RANGE=0` = round, 16-bit wrap per stage;
`EXT_RANGE=1` = round, 17-bit wrap per stage, saturate to 16 bits at the end.

* 95 runs (19 programs: 7-series ÷2/3/4S/6/8/12/16/32, ×2S/4S/8/16/32/64/128/256;
  UltraScale ÷4, ×4, ×32), `BACKPRESSURE=1`, `HAS_C_PORT=1`, plus 10 runs in the
  production configurations (TX: `BACKPRESSURE=1`, `HAS_C_PORT=0`; RX: `BACKPRESSURE=0`,
  input every clock): every run bit-exact against its model.
* Random ±12000: `EXT_RANGE=1` output identical to `EXT_RANGE=0`.
* Overload, samples more than 100 LSB away from the ideal output (float chain, clipped to
  16 bits):

  | Program | Full-scale noise, `EXT_RANGE` 0 → 1 | Square wave, `EXT_RANGE` 0 → 1 |
  |---|---|---|
  | ÷2 | 14 → 0 | 1698 → 0 |
  | ÷4 S | 23 → 0 (ideal output never exceeds full scale) | 1222 → 0 |
  | ÷8 / ÷16 / ÷32 | 111 / 205 / 249 → 0 | ≈ 1400 → 0 |
  | ÷3 / ÷6 / ÷12 | 0 → 0 (−2.5 dB chain gain) | 0 → 0 |
  | ×2 S / ×4 S / ×8 | 234 / 858 / 1597 → 0 | 1875 / 4500 / 5213 → 0 |
  | ×16 … ×256 | 903 … 6250 → 0 | 4419 … 32467 → 0 |

  With `EXT_RANGE=0` the worst error is up to 65520 LSB (wrap); with `EXT_RANGE=1` it is
  ≤ 2 LSB everywhere.
* `sym/reconf_dsp_fir` handshake regression: 120/120 with `EXT_RANGE=1` and with
  `EXT_RANGE=0` (`EXT_RANGE=0 ./run_iverilog.sh`).

OOC timing (same setup as §11.5):

| Part | Period | `EXT_RANGE=0` | `EXT_RANGE=1` |
|---|---|---|---|
| xcau15p-ffvb676-2-i | 2 ns | +0.190 | +0.313 |
| xcau20p-ffvb676-1-e | 2 ns | +0.190 | +0.131 |
| xc7a50tcpg236-2 | 3.333 ns | +0.087 | +0.086 |
| xc7a50tcpg236-2 | 5 ns | – | +0.444 |
| xc7a50tcpg236-2 | 3 ns | +0.048 | −0.093 (−0.081 with ExtraTimingOpt / AggressiveExplore) |

The xc7a50t-2 @ 3 ns failures are on paths that were already near-critical (DSP CE /
INMODE control nets and delay line → DSP D, ≈ 80 % routing); the saturation path itself
has positive slack in every build. The shipped designs clock the engine at 5 ns (uSDR,
`rxclk_f`) and ≈ 5.3 ns (XSDR 7-series), so this only matters above ≈ 300 MHz on
Artix-7; set `EXT_RANGE=0` there.

### 11.7 Channel multiplexing (`MULTIPLEX_BITS`)

Simulation (multiplexing variant of the §11 harness, also kept outside the repo;
`MUX_FB_WIDTH = 36`, `EXT_RANGE = 1`, rounding programs). Each channel gets a
different stimulus (channel *c* mod 4: random ±12000, full-scale noise ±32767, a tone at
0.013·(c+1) of the rate, an in-band ±32000 square wave), so a channel mix-up cannot go
unnoticed. Every output is checked bit-exactly against the §11.6 model run per channel,
and `out_channel` against the expected sequence.

* 116 runs: `MULTIPLEX_BITS` 0 / 1 / 2 × 7-series and UltraScale, in three
  configurations: `BACKPRESSURE=1` (÷2/3/4/4S/6S/8/12/16, ×2S/4/4S/8/16/32), RX
  (`BACKPRESSURE=0`, input every clock) and TX (`BACKPRESSURE=1`, `HAS_C_PORT=0`, random
  `out_ready` 100 % / 60 %). Every run bit-exact, correct channel order, no drops, no
  `alarm_ovf`; ≈ 750 000 output samples.
* 5 runs at `MUX_FB_WIDTH = 34` (the minimum, 4 channels, with full-scale and square-wave
  channels): bit-exact.
* Before the `BACKPRESSURE=0` output FIFO, RX ÷16 with 4 channels overflowed tile 3
  (`alarm_ovf`); with it all RX runs are clean.
* `sym/reconf_dsp_fir` handshake regression: 120/120 with `MULTIPLEX_BITS` = 0, 1 and 2.

Formal (`sym/reconf_dsp_fir/formal`, SymbiYosys; bounded checks with bitwuzla, unbounded
proofs with rIC3):

| Check | Configurations | Result |
|---|---|---|
| `fv_mux_addr`: `srl_ra` of depth `2^AB · NC` addressed `{addr, sel}` against `NC` independent reference shift registers, random loads and reads | NC = 2, 4; AB = 4, 5 | proved |
| `fv_mux_fb`: `dsp48e1/e2_pipeline` with `FB_DEPTH = NC` (DSP primitive replaced by `M = AD + B`), random op stream with feedback ops, random stalls / bubbles, against a per-channel reference accumulator | NC = 2, 4; DSP48E1 and E2; with and without stalls; `FB_WIDTH` 36 and 8 (truncated feedback, checks `P[FBW−1:0]`) | proved (4-channel proofs with stalls take 1–1.5 h) |
| Mutants: wrong delay-line offset, wrong channel tap, bubble case ignored | – | fail as expected |

OOC timing (Vivado 2025.1; `CHANS=4`, 8 stages, `HAS_C_PORT=1`, `BACKPRESSURE=0`,
`EXT_RANGE=1`, `ROUNDING=1`), WNS in ns:

| Part | Period | `MULTIPLEX_BITS=0` | 1, FB 48 | 1, FB 36 | 2, FB 48 | 2, FB 36 |
|---|---|---|---|---|---|---|
| xc7a50tcpg236-2 | 3.333 ns | +0.062 | −0.159 | −0.022 | −0.107 | −0.025 |
| xcau15p-ffvb676-2-i | 2 ns | +0.232 | +0.106 | +0.136 | +0.120 | +0.070 |
| xcau20p-ffvb676-1-e | 2 ns | +0.166 | +0.148 | +0.083 | +0.102 | +0.006 |

* With `MUX_FB_WIDTH = 36` xc7a50t-2 fails on a single endpoint (32–39 with 48 bits). The
  remaining path is the `BACKPRESSURE=0` output FIFO's valid flag (into its head register,
  or into the next tile's DSP clock enable), not the feedback.
* UltraScale+ meets 2 ns in every build. The 36 / 48 differences there are placement
  noise: the worst paths do not go through the feedback.
* The shipped designs clock the engine at 5 ns (uSDR) and ≈ 5.3 ns (XSDR 7-series).
