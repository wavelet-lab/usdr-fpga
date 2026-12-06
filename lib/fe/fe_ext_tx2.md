# fe_ext_tx2: TX front end

Theory of operation of `fe_ext_tx2`: the block that takes burst descriptors from the TX
DMA engine, reads the burst data from the TX RAM, unpacks it into DAC lanes and plays it
at the requested timestamp.

| Source | Role |
|---|---|
| `lib/fe/fe_ext_tx2.v` | Top: descriptor front end, configuration registers, the chain below |
| `lib/fe/data_packeter_rb.v` | Read-request generator for the TX RAM, burst-done and RAM-pointer reports |
| `lib/fe/data_unpacker2.v` | RAM word → 16-bit lanes; 16-bit, 12-bit and 3 × 16 packing |
| `lib/fe/data_expander.v` | Spreads one word over several beats when fewer lanes are active |
| `lib/fe/data_shuffle2.v` | I/Q swap and channel routing |
| `lib/fe/data_txsync_out.v` | TX timer, timestamp compare, play / skip, DAC output register |
| `lib/bus/axis_opt_pipeline.v` | Register slices (`descr_*_pipe`, `rb_data_pipe`, shuffle stages) |
| `lib/mem/axis_fifo.v` | SRL FIFOs (`descr_*_n_fifo`, `elastic_buffer`) |
| `lib/cc/axis_opt_cc_fifo.v`, `cc_counter.v`, `synchronizer.v` | Clock-domain crossings to and from `m_fedma_clk` |
| `sym/fe_ext_tx2/formal/` | Formal harness for the complete path, see its `README.md` |

![fe_ext_tx2: pipeline stages and the modules that occupy them](fe_ext_tx2.svg)

*Figure 1. Pipeline stages and the modules that occupy them. Drawn for `RAW_CHANS = 4`,
`ASYNC_CLK = 1`, `EXTRA_DESC_BUFFER = 1`. Numbered badges count clock edges from the
`s_descr` handshake on the shortest path.*

---

## 1. Overview

A **burst** is a block of samples that sits in the TX RAM and has one start time. The DMA
engine describes each burst with one **descriptor**: timestamp, length, RAM address and a
discard flag. The front end handles a descriptor in three steps.

1. **Split.** The descriptor is split into a time word and an address / length word. Each
   goes through a register slice and a 16-deep FIFO.
2. **Read and unpack.** `data_packeter_rb` turns the address / length word into one RAM
   read request per word. The words that come back pass `rb_data_pipe`, `data_unpacker2`,
   `data_expander`, `data_shuffle2` and a small FIFO (`elastic_buffer`).
3. **Play.** `data_txsync_out` holds the first beat of the burst until the TX timer reaches
   the timestamp, then sends one beat per DAC clock. A burst that is already late is
   dropped (skipped) and its remaining read requests are cancelled.

The DAC stream never stops: `dac_valid` stays high and `dac_data` is zero outside bursts.

Three reports go back to the DMA engine in the `m_fedma_clk` domain:

| Port | Meaning |
|---|---|
| `m_proc_idx_valid` | one pulse per descriptor, when its last read request is taken (or at once for a discarded burst) |
| `m_fedma_ram_addr` | RAM read pointer, in 256-byte steps: the space behind it can be refilled |
| `m_fedma_ts` | current TX timer, so the engine can discard bursts that are already late |

### 1.1 Clocks and resets

Everything runs on `clk` (the DAC clock) except the far side of the four crossings.

| Signal | Domain | Resets |
|---|---|---|
| `rst` | `clk` | descriptor pipes and FIFOs, request generator, unpack chain, `elastic_buffer`, burst FSM |
| `rst_fe` | `clk` | read side of `cmd_queue`; synchronised to `m_fedma_clk` for its write side |
| `m_fedma_rst` | `m_fedma_clk` | far side of `proc_idx_cc` and `addr_check_c`; synchronised to `clk` for the RAM-pointer report |
| `dac_sync = 0` | `clk` | holds the TX timer at 0 (and `m_fedma_ts`, through a synchroniser) |

The configuration registers (§2.4) have **no reset**. They keep their values over `rst`,
so a stream can be stopped and started without writing them again, but they must be
written once after power-up.

With `ASYNC_CLK = 0` the crossings become wires (`cmd_queue`, `proc_idx_cc`,
`addr_check_c`) or a plain register (TX timer), and `m_fedma_clk` must be `clk`.

### 1.2 Parameters

| Parameter | Default | Meaning |
|---|---|---|
| `RAW_CHANS` | 4 | 16-bit lanes on the DAC bus (2 lanes per complex channel) |
| `DATA_BITS` | `$clog2(RAW_CHANS) + 1` | log2 of the RAM word size in bytes |
| `DATA_WIDTH` | `8 << DATA_BITS` | RAM word and DAC bus width (64 bits for 4 lanes) |
| `TIMESTAMP_BITS` | 48 | timestamp and TX timer width |
| `WITH_NOTS_BIT` | 1 | timestamp MSB = "no timestamp": play as soon as the data is there |
| `RAM_ADDR_WIDTH` | 18 | TX RAM size, log2 bytes |
| `DESCR_DATA_BITS` | `$clog2(RAW_CHANS) + 1` | log2 of the unit of the descriptor's RAM address, bytes (the DMA bus word) |
| `FE_DESCR_WIDTH` | see §2.1 | descriptor width |
| `DAC_CMD_WIDTH` | 1 | burst tag width. Use 3 or more, see §9 |
| `ID_WIDTH` | `DAC_CMD_WIDTH + DATA_BITS + 1` | width of `m_fifo_arid` / `m_fifo_rid` |
| `RAM_CHECK_BIT` | 8 | `m_fedma_ram_addr` step, log2 bytes |
| `FRAME_LENGTH` | 32 | `dac_frame = tx_timer[$clog2(FRAME_LENGTH)]` |
| `ASYNC_CLK` | 1 | `clk` and `m_fedma_clk` are unrelated |
| `EXTRA_DESC_BUFFER` | 1 | build the two 16-deep descriptor FIFOs |
| `COMPLEX_MODE_ONLY` | 1 | the expander never goes below 2 lanes per beat |
| `ULTRA_SCALE` | 0 | RAM primitive of `cmd_queue` |

`SAMPLES_WIDTH`, `SAMPLES_CHECK_BITS`, `EXACT_SAMPLES_CHECK`, `INITIAL_TS_COMP`,
`SUPPORT_8CH`, `SUPPORT_4CH`, `TX_OLD_FLAGS`, `BUFFER` and `FE_IDX_BITS` have no effect.

### 1.3 Production use

`hw/usdr_app_generic_us.v` instantiates the block when the project defines
`FE_TX_IPCORE=fe_ext_tx2`.

| Setting | Value |
|---|---|
| `clk`, `rst` | `dac_clk`; `dac_rst` (TX DMA not active, synchronised) |
| `m_fedma_clk`, `m_fedma_rst` | `pclk`; TX DMA not active |
| `TIMESTAMP_BITS` | 64 |
| `RAM_ADDR_WIDTH` | 17 (128 KiB) |
| `DAC_CMD_WIDTH` | 3 |
| `DESCR_DATA_BITS` | PCIe bus word: 3, 4 or 5 |
| `s_descr` | `circ_dma_tx_engine` or the USB path, through a FIFO (a CDC FIFO when the clocks differ) |
| `s_fe_cmd` | TX FE register 0 of the control bus |
| `m_fifo_*` | TX RAM: block RAM plus `tx_ram_p`, one clock (§2.2) |
| `sig_underrun` | counted in the `pclk` domain (`txdma_fe_underruns`) |
| `m_proc_idx_ready` | tied high by `circ_dma_tx_engine` |

---

## 2. Interfaces

### 2.1 Descriptor (`s_descr_*`)

AXI-Stream-like valid / ready. One word per burst, in play order.

| Bits (general) | Bits (defaults) | Field | Meaning |
|---|---|---|---|
| top `TIMESTAMP_BITS` | `[82:35]` | timestamp | TX timer value of the first sample. MSB set = no timestamp (`WITH_NOTS_BIT`) |
| next `RAM_ADDR_WIDTH` | `[34:17]` | bytes − 1 | burst length. Low `DATA_BITS` bits: index of the last valid byte in the last word (`lbcnt`). The rest: words − 1 |
| `[RAM_ADDR_WIDTH + 1 − DESCR_DATA_BITS : 1]` | `[16:1]` | RAM address | first word of the burst, in units of `2^DESCR_DATA_BITS` bytes, with one extra MSB (wrap bit) |
| `[0]` | `[0]` | discard | do not play: no RAM read and no time word, only the `m_proc_idx` pulse |

`FE_DESCR_WIDTH = TIMESTAMP_BITS + RAM_ADDR_WIDTH + (RAM_ADDR_WIDTH − DESCR_DATA_BITS) + 2`.

When `DESCR_DATA_BITS` differs from `DATA_BITS` the address is rescaled to RAM words:
zeros are appended when the descriptor unit is larger, low bits are dropped when it is
smaller.

Limits on a burst:

* at least 2 RAM words (§9, issue 2);
* in 3 × 16 packing, a whole number of frames (§5.3).

### 2.2 RAM read (`m_fifo_ar*`, `m_fifo_r*`)

One request per RAM word.

| Signal | Meaning |
|---|---|
| `m_fifo_araddr` | word address `[RAM_ADDR_WIDTH−1:DATA_BITS]` |
| `m_fifo_arid` | ID, returned unchanged in `m_fifo_rid` |
| `m_fifo_rdata` | the word; lane `i` of an unpacked 16-bit word is `rdata[16i+15:16i]` |

ID layout, MSB first:

| Bits | Field | Meaning |
|---|---|---|
| top `DAC_CMD_WIDTH` | tag | burst number, modulo `2^DAC_CMD_WIDTH` |
| `[DATA_BITS:1]` | `lbcnt` | index of the last valid byte of the last word. The same value on every word of the burst |
| `[0]` | last | last word of the burst |

The RAM must return words in request order and hold `rdata` / `rid` while `m_fifo_rready`
is low. The production RAM is a block RAM enabled by `arvalid & arready`, with the ID in a
pass-through register (`tx_ram_p`) and `arready = rready`. It adds one clock.

### 2.3 DAC (`dac_*`)

| Signal | Dir | Meaning |
|---|---|---|
| `dac_data` | out | `RAW_CHANS` lanes of 16 bits, zero outside bursts |
| `dac_valid` | out | high from the first `dac_ready` clock after reset |
| `dac_ready` | in | clock enable of the whole output stage and of the TX timer |
| `dac_sync` | in | 0 holds the TX timer at 0; the timer runs while it is 1 |
| `dac_time` | out | TX timer: number of samples sent since `dac_sync` rose |
| `dac_frame` | out | `dac_time[$clog2(FRAME_LENGTH)]` |
| `sig_underrun` | out | one-clock pulse for every skipped burst |

### 2.4 Commands (`s_fe_cmd_*`, `m_fedma_clk` domain)

`s_fe_cmd_data = {addr[7:0], data[23:0]}`. `cmd_queue` (32 deep) carries the word to
`clk`, where the address selects a register.

| Addr | Register | Width | Use |
|---|---|---|---|
| `0x0d` | `cfg_expand` | `$clog2(RAW_CHANS)` | lanes per beat = `2^e`, `e = max(value, 1)` (§6) |
| `0x0e` | `cfg_fmt12` | data[0] | 12-bit packing (§5) |
| | `cfg_fmt16x3` | data[1] | with data[0]: 3 × 16 packing |
| `0x0f` | `cfg_emute` | `RAW_CHANS` | written, not used |
| `0x10 + j` | `cfg_shuffle[RAW_CHANS·(j+1)−1 : RAW_CHANS·j]` | `RAW_CHANS` | routing slice `j`, `j < $clog2(RAW_CHANS)` (§7) |

The ports `cfg_mute`, `cfg_swap` and `cfg_format` are not connected inside the module.

Change the configuration only while no burst is in the chain.

---

## 3. Pipeline stages

Clock edges are counted from the `s_descr` handshake, on the shortest path (every ready
high). They were checked in simulation.

| Edge | Module | Registers loaded |
|---|---|---|
| 1 | `descr_time_pipe`, `descr_time_addr_pipe` | descriptor halves, valid |
| 2 | `descr_time_n_fifo`, `descr_addr_n_fifo` | SRL16 write |
| 3 | `descr_time_n_fifo`, `descr_addr_n_fifo` | SRL output register: `descr_time_`, `descr_addr_` |
| 4 | `data_packeter_rb` | `m_fifo_araddr_e`, `m_fifo_arid`, `m_fifo_arvalid` |
| 5 | TX RAM (external) | block RAM read; `tx_ram_p` carries the ID |
| 6 | `rb_data_pipe` | `rbbuff_` |
| 7 | `data_unpacker2` | `unpacker_` (`m_out_*`), `res_12`, `state` |
| 8 | `data_expander` | `expander_` (`m_out_*`), `stage`, `stall` |
| 9 | `data_shuffle2` / `fifo_stage0` | `st0_out_` |
| 10 | `data_shuffle2` / `fifo_stageN` | `shuffle_` (= `muted_`) |
| 11 | `elastic_buffer` | SRL16 write |
| 12 | `elastic_buffer` | SRL output register: `buffer_` |
| 13 | `data_txsync_out` | `time_check_trigger`, `ready_flag` |
| 14 | `data_txsync_out` | `m_dac_data`, `state = BURST` |

Edges 13 and 14 are the best case of a burst without timestamp. A timed burst waits at
edge 12 until the timer reaches its timestamp (§8). The time word takes edges 1 to 3 as
well and is then compared in `data_txsync_out`: `tm_valid` / `tm_late` load at edge 4.

### 3.1 Flow control

Stages 4 to 10 share one combinational ready chain:

```
elastic_buffer not full
  -> data_shuffle2      (wire, both stages)
  -> data_expander      (& !stall)
  -> data_unpacker2     (& !stall | output register empty)
  -> rb_data_pipe       (wire)
  -> TX RAM             (wire)
  -> m_fifo_arready -> data_packeter_rb
```

Their registers move only while it is high, so these stages behave as one rigid pipeline.
The elastic points are:

* the descriptor FIFOs (16 entries plus the output register each);
* the TX RAM itself;
* `elastic_buffer` (4 entries plus the output register).

`data_txsync_out` takes a beat from `elastic_buffer` only on a `dac_ready` clock inside a
burst. The read side therefore runs ahead until `elastic_buffer` is full, then follows the
DAC rate.

---

## 4. Descriptor front end and read requests

### 4.1 Fork, register slices, FIFOs

The descriptor is forked into two streams:

* **time word** (`descr_time_*`): the timestamp. Not sent for a discarded burst.
* **address word** (`descr_addr_*`): bytes − 1, RAM address, discard flag.

A stream gets `valid` only while the other one is ready, so a descriptor enters both or
neither. Each stream has a register slice (`descr_time_pipe`, `descr_time_addr_pipe`) and,
with `EXTRA_DESC_BUFFER = 1`, a 16-deep SRL FIFO with output register
(`descr_time_n_fifo`, `descr_addr_n_fifo`).

The two FIFOs are read at different times. The address word is taken as soon as the
request generator is free. The time word waits until `data_txsync_out` starts or skips the
burst. The FIFOs let the reader run several bursts ahead of the DAC.

### 4.2 `data_packeter_rb`: read requests

State:

| Register | Meaning |
|---|---|
| `m_fifo_araddr_e` | address of the current request, one bit wider than `m_fifo_araddr` (wrap bit) |
| `m_fifo_arbytes_rem` | requests left after the current one |
| `m_fifo_arid` | `{tag, lbcnt, last}` of the current request |
| `r_brst_id` | tag for the next burst loaded |
| `p_brst_id` | tag of the burst being requested |
| `late_cnf` | a discarded descriptor still owes its `m_proc_idx` pulse |

Operation:

| Event | Action |
|---|---|
| **accept** | a descriptor is taken when no request is pending and `late_cnf` is clear, or together with the last request of the previous burst. Bursts therefore follow each other without an idle clock |
| **load** | `araddr_e ← address`, `rem ← words − 1`, `arid ← {r_brst_id, lbcnt, 0}`, `arvalid ← 1`, `r_brst_id + 1` |
| **step** (request taken) | `araddr_e + 1`, `rem − 1`; `arid[0]` (last) is set when `rem = 1`, so the following request is the last |
| **done** (last request taken) | `arvalid ← 0`, `p_brst_id + 1`, one `m_proc_idx` pulse |
| **abort** | see below |
| **discard** | no request, `r_brst_id` unchanged, `late_cnf ← 1`; the pulse is sent when `proc_idx_cc` is ready |

**Abort.** `data_txsync_out` reports a skipped burst with `m_abort_id` / `m_abort_valid`.
While that tag equals `p_brst_id`, the burst being requested is cut short: on the next
request taken, `arid[0]` is set, `rem ← 0` and `araddr_e ← araddr_e + rem + 1`. One more
request, flagged last, ends the burst. `data_txsync_out` drains everything up to that
word. If the burst was already requested completely, the abort has no effect here.

**Reports.**

* `proc_idx_cc`: an 8-deep CDC FIFO without data, one entry per finished descriptor.
* `addr_check_c`: whenever `araddr_e[RAM_ADDR_WIDTH:RAM_CHECK_BIT]` changes, the new value
  is sent through a CDC FIFO to a register in `m_fedma_clk` (`m_fedma_ram_addr`). With
  `RAM_CHECK_BIT = 8` the DMA engine sees the read pointer in 256-byte steps.

---

## 5. `rb_data_pipe` and `data_unpacker2`

`rb_data_pipe` registers the RAM output (`rbbuff_`). `data_unpacker2` converts each
`DATA_WIDTH`-bit word into `RAW_CHANS` lanes of 16 bits. Its outputs:

| Signal | Meaning |
|---|---|
| `m_out_data` | lanes |
| `m_out_tag`, `m_out_last` | burst tag, last beat of the burst |
| `m_out_lccnt` | index of the last valid lane. Meaningful on the last beat, `RAW_CHANS − 1` otherwise |
| `m_out_nxt_valid / last / lccnt` | the values `m_out_*` will take at the next load (lookahead for `data_expander`) |

The format is selected by `cfg_fmt12` and `cfg_fmt16x3`. The examples use
`RAW_CHANS = 4`: a 64-bit word and a 48-bit chunk.

### 5.1 16-bit (`cfg_fmt12 = 0`)

Lanes = word. One beat per word. `lccnt = lbcnt >> 1` on the last word.

### 5.2 12-bit (`cfg_fmt12 = 1`, `cfg_fmt16x3 = 0`)

Samples are packed back to back, 12 bits each. Every `12 · RAW_CHANS` bits of the byte
stream form one **chunk**, which becomes one beat: lane `i` = `{chunk[12i+11:12i], 4'b0}`.

Three words give four beats. A gearbox with a residual register (`res_12`) and a 2-bit
state builds the chunks:

| State | Chunk | `res_12` ← | Input |
|---|---|---|---|
| 0 | `in[47:0]` | `in[63:48]` | one word |
| 1 | `{in[31:0], res_12[15:0]}` | `in[63:32]` | one word |
| 2 | `{in[15:0], res_12[31:0]}` | `in[63:16]` | one word, then stall |
| 3 | `res_12[47:0]` | – | none |

In state 3 the input is stalled for one clock (`stall`), which is the `& !stall` term of
the ready chain.

On the last word, `lbcnt` decides whether bytes are left in `res_12` after the current
chunk. If so, one more beat (flush) follows and carries `last`. `lccnt` of the last beat
is derived from the byte count: `2 · bytes / 3 − 1`.

### 5.3 3 × 16 (`cfg_fmt12 = 1`, `cfg_fmt16x3 = 1`)

Carries 3 channels in 4 lanes at 16 bits without wasting the fourth lane (and 6 in 8,
12 in 16). The gearbox is the one of §5.2, since 3 × 16 = 4 × 12 bits; only the lane
mapping differs: lanes `0 … 3·RAW_CHANS/4 − 1` = `chunk[16i+15:16i]`. The remaining lanes
carry unrelated data and must be routed away or ignored.

One chunk is one frame (one sample of every channel). A burst must be a whole number of
frames, that is a multiple of `1.5 · RAW_CHANS` bytes.

---

## 6. `data_expander`

When fewer than `RAW_CHANS` lanes are active, one unpacked word holds several consecutive
samples of the active channels. The expander sends them as separate beats.

`e = max(cfg_expand, 1)` with `COMPLEX_MODE_ONLY = 1`. A beat has `n = 2^e` active lanes.

| `RAW_CHANS = 4`, `cfg_expand` | Active lanes | Beats per word | Beat `k` |
|---|---|---|---|
| 0 or 1 | 2 (one complex channel) | 2 | `in >> (32 · k)` |
| 2 | 4 (two complex channels) | 1 | `in` |

In general a word gives `RAW_CHANS / n` beats and beat `k` is `in >> (16 · n · k)`.
Lanes `0 … n − 1` of a beat are valid. The lanes above them hold the later groups of the
same word.

A counter (`stage`) selects the group. While groups of the current word remain, `stall`
holds the unpacker output. On the last word only the groups up to `lccnt >> e` are sent,
and the last one carries `last`.

`stall` is a register, so it has to be right one clock ahead. The expander therefore reads
the unpacker's lookahead outputs (`m_out_nxt_*`): they tell it whether the next word is a
last word that needs fewer beats.

---

## 7. `data_shuffle2`, mute, `elastic_buffer`

`data_shuffle2` has two registered stages.

* **Stage 0, I/Q swap** (`fifo_stage0`, `st0_out_`). `cfg_shuffle[i] = 1`: lane `i` takes
  lane `i ^ 1`.
* **Stage N, pair routing** (`fifo_stageN`, `shuffle_`). Lanes `2p` and `2p + 1` form
  pair `p`. Pair `p` takes pair `p ^ s`, where bit `j − 1` of `s` is
  `cfg_shuffle[RAW_CHANS · j + 2p]`, `j ≥ 1`.

All-zero configuration is the identity. With `RAW_CHANS = 4`:

| Bit | Effect |
|---|---|
| `cfg_shuffle[3:0]` | swap I and Q on lane 0 … 3 |
| `cfg_shuffle[4]` | pair 0 takes pair 1 |
| `cfg_shuffle[6]` | pair 1 takes pair 0 |

For example, with one active channel (`e = 1`) the data is in pair 0;
`cfg_shuffle[6] = 1` sends it to both DAC channels.

The **mute stage** after the shuffle is a wire (`muted_ = shuffle_`).

`elastic_buffer` is an SRL FIFO with 4 entries and an output register (`buffer_`). It
decouples the rigid read pipeline from the DAC side.

---

## 8. `data_txsync_out`

### 8.1 TX timer

`tx_timer` counts DAC samples: it increments on every clock with `dac_valid & dac_ready`
and is held at 0 while `dac_sync = 0`. It drives `dac_time` and `dac_frame`.

With `ASYNC_CLK = 1` the timer is a `cc_counter`: the 6 LSBs cross to `m_fedma_clk` in
Gray code through two-flop synchronisers and the upper bits are counted again on that
side (`m_fedma_ts`).

### 8.2 Compare

All registers of this module, except the `sig_underrun` clear, load only on a `dac_ready`
clock.

```
time_late       = (timestamp < tx_timer) & !no_timestamp
tm_valid       <= descr_time_valid
tm_late        <= time_late
time_valid_next = tm_valid & descr_time_valid & (time_late | no_timestamp & s_in_valid)

time_check_trigger <= !tm_late & time_valid_next     // time_late has just risen
time_check_late    <=  tm_late & time_valid_next     // it was set one clock ago already
```

So a timed burst gets **one** trigger clock: the clock after `time_late` rises. If
`time_late` was already set when the time word was first compared, the burst is late. A
burst without timestamp triggers as soon as its first beat is at `buffer_`.

### 8.3 Burst FSM

| State | Action on a `dac_ready` clock |
|---|---|
| `IDLE` | `dac_data ← 0`, `ready_flag ← time_valid_next`.<br>`s_in_valid & time_check_trigger`: `dac_data ←` first beat, go to `BURST`.<br>`s_in_valid & time_check_late`: `m_abort_id ← tag`, `m_abort_valid ← 1`, `sig_underrun` pulse, go to `SKIP` |
| `BURST` | `dac_data ← s_in_data`. On `s_in_valid & s_in_last` go to `IDLE` |
| `SKIP` | `dac_data ← 0`, the input is drained. On `s_in_valid & s_in_last`: `m_abort_valid ← 0`, go to `IDLE` |

`s_in_ready = ready_flag & dac_ready`. The time word is taken together with the first beat
(`descr_time_ready = dac_ready & IDLE & ready_flag & s_in_valid`), in both the play and
the skip case.

In `BURST`, `s_in_valid` is not checked: a gap in the input would repeat the previous
sample. The read side is faster than the DAC, so a gap does not occur once the burst has
started (formal property B3).

### 8.4 Timing

Measured in simulation with `dac_ready = 1`:

| `tx_timer` | `ts + 1` | `ts + 2` | `ts + 3` |
|---|---|---|---|
| `time_late` | 1 | 1 | 1 |
| `time_check_trigger` | 0 | 1 | 0 |
| `dac_data` | 0 | 0 | sample 0 |

* The first sample of a burst with timestamp `ts` is on `dac_data` when
  `dac_time = ts + 3`. The offset is constant.
* Consecutive bursts play **without a gap** when `ts_next = ts + samples`: the trigger
  clock of the next burst is the clock of the last beat of the current one.
* A timed burst is played only if its first beat is at `buffer_` on the trigger clock
  (`tx_timer = ts + 2`). The descriptor must therefore be accepted at least 12 clocks
  earlier (§3). A burst that misses the trigger is skipped.
* A burst without timestamp starts 14 clocks after its descriptor at the earliest.

### 8.5 The three ways a burst ends

| Case | Cause | RAM read | DAC | Reports |
|---|---|---|---|---|
| **Played** | trigger with data present | all words | the burst | `m_proc_idx` when the last request is taken, which is before the burst has left the DAC |
| **Skipped** | late at the first compare, or no data on the trigger clock | cut short by the abort if still in progress | zeros | `sig_underrun`, `m_proc_idx` |
| **Discarded** | discard flag in the descriptor (the DMA engine found it late and never fetched it) | none | zeros | `m_proc_idx` |

---

## 9. Limits and known issues

The first four were found by the formal harness (`sym/fe_ext_tx2/formal/README.md`); each
has a failing task that reproduces it.

1. **`dac_ready` low from reset until the first beat arrives.** `tm_late`,
   `time_check_trigger` and `time_check_late` are not reset and load only with
   `dac_ready`. A stale trigger can then start a burst without taking its time word: the
   first beat is sent twice and every later burst plays with the previous timestamp. Keep
   `dac_ready` high after reset, or reset the three registers.
2. **One-word bursts.** With `words − 1 = 0` the only request is not flagged last, `rem`
   wraps and the reader runs through the whole address space. The driver must not queue a
   burst shorter than 2 RAM words.
3. **Tag aliasing on abort.** The abort is matched by tag only. When the reader is
   `2^DAC_CMD_WIDTH` bursts ahead of `data_txsync_out`, the abort of a late burst cuts a
   later burst with the same tag, and that burst loses data. Reached with
   `DAC_CMD_WIDTH = 1` (the default) and 2. Production uses 3.
4. **`m_proc_idx_ready` must not stall.** A burst-done pulse is lost when the previous one
   is still pending. `circ_dma_tx_engine` ties ready high.
5. **Abort address.** The request that ends an aborted burst reads the word after the
   burst's last word, and `araddr_e` ends one word further than after a complete burst.
   `m_fedma_ram_addr` can therefore be one step ahead until the next burst is loaded. The
   effect on the DMA engine has not been analysed.
6. **No mute.** `cfg_emute` and the `cfg_mute` / `cfg_swap` / `cfg_format` ports are not
   used.
7. **Unused or undriven.** `data_shuffle2` ignores `STAGE_PIPELINE` (both stages are
   always registered). `data_txsync_out.m_dac_active` is never driven (left open here).

---

## 10. Verification

* **Formal** (`sym/fe_ext_tx2/formal/`, `./run_formal.sh`): complete path with a free
  driver and free `dac_ready` / `dac_sync`. Properties: AXI-Stream rules on every internal
  link, exact beat counts and `last` / tag per burst at every stage, pairing of time words
  and bursts, no gap inside a played burst, no lost `m_proc_idx`, and bit-exact data
  against a reference mapping of packing, expansion and routing. Results and run times
  are in its `README.md`. CDC FIFOs are verified separately in `sym/axis_cc_fifo`.
* **Simulation** of the complete module with the production RAM model (`ASYNC_CLK = 0`,
  16-bit packing, 4 lanes) gave the stage latencies of §3 and the timing of §8.4:
  first sample at `ts + 3`, two bursts at `ts` and `ts + 4` played in consecutive clocks,
  and a late burst raised `sig_underrun` one clock after its first beat reached `buffer_`.
