# fe_ext_rx: RX front end

Theory of operation of `fe_ext_rx`: the block that cuts the ADC sample stream into bursts,
keeps only the wanted channels, packs the samples and writes them to the RX RAM, where the
RX DMA scheduler picks them up burst by burst.

| Source | Role |
|---|---|
| `lib/fe/fe_ext_rx.v` | Top: command decoder, stream control, burster, RAM writer, burst FIFO control, clock-domain crossings |
| `lib/fe/data_shuffle2.v` | I/Q swap and channel routing |
| `lib/fe/data_compacter.v` | Gathers several beats of the active lanes into one full word |
| `lib/fe/data_packer.v` | 16-bit lanes → RAM word; 16-bit, 12-bit and 3 × 16 packing |
| `lib/bus/axis_opt_pipeline.v` | Register stages of `data_shuffle2` |
| `lib/cc/axis_opt_cc_fifo.v`, `cc_counter.v`, `synchronizer.v` | Clock-domain crossings to and from `fifo_burst_clk` |
| `lib/dma/dma_rxrq_us.v` | The consumer of the burst events, see [dma_rxrq_us.md](../dma/dma_rxrq_us.md) |
| `sym/lib/fe_ext_rx_defs.vh` | Command map and reference functions shared by the testbench and the formal harness |
| `sym/fe_ext_rx/` | Testbench (`run_iverilog.sh`, under a minute) and formal harness (`formal/`: 5 minutes for the proofs and covers, about 6 hours for all tasks). Run times in §12 |

![fe_ext_rx: pipeline stages, command path and burst FIFO control](fe_ext_rx.svg)

*Figure 1. Pipeline stages, command path and burst FIFO control. Drawn for `RAW_CHANS = 4`,
`ASYNC_BURST_CLOCK = 1`. Numbered badges count clock edges from the `s_in` handshake.*

---

## 1. Overview

A **lane** is one 16-bit sample stream. Lanes `2p` and `2p + 1` are the I and Q of complex
channel `p` (pair `p`). A **beat** is one `s_in` transfer: one sample of every lane. A
**burst** is a fixed number of beats. Every burst gets a slot of fixed size in the RX RAM,
and the slots form a FIFO between the front end and the DMA scheduler.

A beat passes five stages.

1. **Burster.** Counts beats, marks the last beat of every burst and gates the stream
   (start / stop, throttling).
2. **`data_shuffle2`.** Routes input lanes to output lanes.
3. **`data_compacter`.** When fewer than `RAW_CHANS` lanes are active, collects several
   beats into one word.
4. **`data_packer`.** Packs the lanes into a RAM word: 16 bits per sample, 12 bits per
   sample, or 3 channels of 16 bits in the space of 4.
5. **RAM writer.** Adds the address and writes the word, or drops it when the burst is
   skipped.

There is no back-pressure from the RAM side. When the burst FIFO is full, whole bursts are
skipped and the ADC stream is never stopped. The only stall is one clock at the end of a
burst in 12-bit packing (§7.2).

Three events go to the DMA scheduler in the `fifo_burst_clk` domain, each as a toggle:

| Port | Event |
|---|---|
| `fifo_burst_fill` | a complete burst is in the RAM |
| `fifo_burst_skip` | a burst was dropped because the burst FIFO was full |
| `fifo_burst_mlowmrk` | another chunk of the burst being written is in the RAM (§8.4) |

The scheduler answers with `fifo_burst_release`: one pulse frees the oldest slot.

### 1.1 Clocks and resets

Everything runs on `clk` (the ADC clock) except the far side of the crossings (§9).

| Signal | Domain | Resets |
|---|---|---|
| `rst` | `clk` | stream control, `burst_samples_sz`, `burst_throttle`, `o_ch_enabled`; sets `burster_rst`. Synchronised to `fifo_burst_clk` for the write side of `cmd_queue` |
| `burster_rst` | `clk` | register, command `0x30` bit 15. Clears the burster, `data_shuffle2`, `data_compacter`, `data_packer` |
| `fifo_burst_rst` | `fifo_burst_clk` | synchronised to `clk` as `clk_burst_rst`: RAM writer, burst FIFO control, both pointers, the event toggles |
| `fifo_burst_timer_rst` | `fifo_burst_clk` | synchronised to `clk`: holds a pending start or stop (§4.1) |

`fifo_burst_rst_ack` returns `clk_burst_rst`, registered in `clk` and synchronised back to
`fifo_burst_clk`. The scheduler uses it as the acknowledge of a four-phase reset handshake
(see [dma_rxrq_us.md](../dma/dma_rxrq_us.md)).

`cfg_brst_words_z`, `cfg_rxclk_total`, `cfg_shuffle`, `cfg_compact`, `cfg_packer`,
`burst_num_send` and `burst_num_skip` have **no reset**. They keep their values over every
reset and must be written once after power-up.

With `ASYNC_BURST_CLOCK = 0` (the default) every crossing is a wire or one register, and
`fifo_burst_clk` must be `clk`.

### 1.2 Parameters

| Parameter | Default | Meaning |
|---|---|---|
| `RAW_CHANS` | 4 | lanes on the ADC bus (2 lanes per complex channel). A power of two |
| `DATA_WIDTH` | 16 | bits per input lane. Use 16 (§10, item 9) |
| `BUFFER_SIZE_ADDR` | 16 | RX RAM size, log2 bytes. Also the width of the beat counter |
| `ASYNC_BURST_CLOCK` | 0 | `clk` and `fifo_burst_clk` are unrelated |
| `PARAGRAPH_BITS` | 6 | the burst pointers have `BUFFER_SIZE_ADDR − PARAGRAPH_BITS + 1` bits: at most `2^(BUFFER_SIZE_ADDR − PARAGRAPH_BITS) − 1` slots (1023) |
| `NO_BACKPRESSURE_12` | 0 | removes the flush stall of the 12-bit packer. Restricts the burst length (§7.2) |
| `NO_KEEP` | 0 | 1: `m_rxfe_tkeep` is all ones |
| `_DATA_BITS` | `$clog2(RAW_CHANS) + 1` | derived: log2 of the RAM word size in bytes |
| `_DATA_WIDTH` | `16 · RAW_CHANS` | derived: RAM word width (64 bits for 4 lanes) |

### 1.3 Use in the application

`hw/usdr_app_generic_us.v` instantiates the module named by the macro `FE_RX_IPCORE`. The
default is `fe_simple_rx`; both are instantiated with the same parameter and port list. No
board build selects `fe_ext_rx` yet. With `FE_RX_IPCORE=fe_ext_rx` it is wired as follows.

| Setting | Value |
|---|---|
| `clk`, `rst` | `adc_clk`, `adc_rst` |
| `fifo_burst_clk` | `pclk` |
| `BUFFER_SIZE_ADDR` | 16 (64 KiB) |
| `RAW_CHANS`, `DATA_WIDTH` | `ADC_CHANS`, `ADC_WIDTH` |
| `ASYNC_BURST_CLOCK` | `ADC_ASYNC_CLK`: 1 when the ADC clock is not the bus clock |
| `s_in_*` | `adc_realigned`, `adc_fifo_valid`, `rx_ready` |
| `s_fifo_burst_cmd_*` | RX FE register 0 of the control bus |
| `m_rxfe_*` | write port of the RX RAM (dual-port block RAM, `adc_clk` side). `m_rxfe_tlast` is open |
| `cfg_mlowmrk` | PCIe max payload size, or 2 (512 bytes) on USB, registered in `adc_clk` |
| `fifo_burst_timer_rst` | `!rx_timer_en` |
| `fifo_burst_*` | `dma_rxrq_us`. `fifo_burst_avail_z` is open |
| `o_enable`, `o_ch_enabled`, `o_running` | `adc_enable`, `adc_ch_enable`, `rx_streaming` |

---

## 2. Interfaces

### 2.1 Samples (`s_in_*`)

AXI-Stream-like valid / ready in `clk`. Lane `i` is `s_in_data[16i + 15 : 16i]`.

`s_in_ready = burster_ready | burster_rst | !rx_stream_active`. While the stream is
stopped or the burster is in reset, beats are accepted and dropped.

### 2.2 RAM write (`m_rxfe_*`)

A registered write port, one word per clock at most. It has no ready.

| Signal | Meaning |
|---|---|
| `m_rxfe_tvalid` | write enable |
| `m_rxfe_taddr` | word address `[BUFFER_SIZE_ADDR−1 : _DATA_BITS]` |
| `m_rxfe_tdata` | the word; in 16-bit packing lane `i` is `tdata[16i + 15 : 16i]` |
| `m_rxfe_tkeep` | byte enables. All ones except on the last word of a burst (§7.4) |
| `m_rxfe_tlast` | last word of the burst. Meaningful only with `tvalid` |

### 2.3 Burst FIFO (`fifo_burst_*`, `fifo_burst_clk` domain)

| Signal | Dir | Meaning |
|---|---|---|
| `fifo_burst_fill` | out | toggles for every burst committed to the RAM |
| `fifo_burst_skip` | out | toggles for every skipped burst |
| `fifo_burst_mlowmrk` | out | toggles for every chunk written inside a burst (§8.4) |
| `fifo_burst_release` | in | one clock high: the oldest committed slot is free again |
| `fifo_burst_avail_z` | out | committed − released − 1. MSB set = no burst ready |
| `fifo_burst_rst` | in | reset of the RAM writer and of the burst FIFO control |
| `fifo_burst_rst_ack` | out | the reset has reached the burst logic (§1.1) |
| `fifo_burst_timer_rst` | in | 1 holds a pending start / stop command (§4.1) |

`cfg_mlowmrk` selects the chunk size. It is sampled in `clk` and must be static while the
stream runs.

### 2.4 Commands (`s_fifo_burst_cmd_*`, `fifo_burst_clk` domain)

`s_fifo_burst_cmd_data = {addr[7:0], data[23:0]}`. `cmd_queue` (32 deep) carries the word
to `clk`, where the address selects a register. The decoder is always ready.

| Addr | Register | Width | Use |
|---|---|---|---|
| `0x00` | `burst_samples_sz` | `BUFFER_SIZE_ADDR` | beats per burst − 1. 511 after `rst` |
| `0x01` | `cfg_brst_words_z` | data`[BUFFER_SIZE_ADDR−1 : _DATA_BITS]` | write bytes per burst − 1; the register keeps RAM words per burst − 1 (§8.1) |
| `0x02` | `cfg_rxclk_total` | `BUFFER_SIZE_ADDR − PARAGRAPH_BITS` | slots in the burst FIFO, saturated at the maximum (§8.2) |
| `0x03` | `cfg_compact` | `$clog2(RAW_CHANS)` | `c`: `2^c` lanes per beat (§6) |
| `0x04` | `cfg_packer` | 2 | data[0]: 12-bit packing. data[1], with data[0]: 3 × 16 packing (§7) |
| `0x08` | `o_ch_enabled` | `RAW_CHANS` | drives the port only. 0 after `rst` |
| `0x10 + j` | `cfg_shuffle[RAW_CHANS·(j+1)−1 : RAW_CHANS·j]` | `RAW_CHANS` | routing slice `j`, `j < $clog2(RAW_CHANS)` (§5) |
| `0x20` | throttle | | data[16]: `burst_throttle`. data[15:8]: `burst_num_send`. data[7:0]: `burst_num_skip` (§4.3) |
| `0x30` | control | | see below |

Control word `0x30`. **Every write loads all fields.**

| Bits | Field | Meaning |
|---|---|---|
| `[15]` | `burster_rst` | 1 holds the burster and the three data modules in reset |
| `[14]` | stop | 1 clears `rx_stream_active` at once |
| `[13]` | `enable` | `o_enable = !enable` |
| `[12]` | `testpattern` | `o_tstp` |
| `[2:0]` | `rx_stream_cmd` | 1, 2: start. 3, 4: stop. 0: nothing (§4.1) |

### 2.5 Status outputs (`clk` domain)

| Port | Source |
|---|---|
| `o_running` | `rx_stream_active` |
| `o_enable` | `!enable`. 0 after `rst`; 1 after any `0x30` write with bit 13 clear |
| `o_tstp` | `testpattern` |
| `o_ch_enabled` | the register of command `0x08` |

---

## 3. Pipeline stages

Clock edges are counted from the `s_in` handshake: edge 1 is the clock that takes the
beat. They were checked in simulation (16-bit packing, all lanes active).

| Edge | Module | Registers loaded |
|---|---|---|
| 1 | burster | `fe_cur_sample`, `fe_cur_burst`, `fe_cur_burst_state` |
| 1 | `data_shuffle2` / `fifo_stage0` | `st0_out_` |
| 2 | `data_shuffle2` / `fifo_stageN` | `shuffle_` |
| 3 | `data_compacter` | `compact_` (`m_out_*`), `stage` |
| 4 | `data_packer` | `iq_bword_` (`m_out_*`), `res_12`, `state`, `stall` |
| 5 | RAM writer | `axis_tx_*` (= `m_rxfe_*`), `brst_cur_wcnt` |
| 5 | burst control, on the last word | `ram_baddr`, `wptr` (`fifo_burst_fill`), `sig_brst_skip` |
| 6 | RX RAM (external) | the word is written. `rts_mlowmrk` loads |

The burster itself is combinational: `burster_valid`, `burster_last` and `burster_data`
reach `fifo_stage0` in the clock of the handshake.

A beat does not always produce a word:

* with `cfg_compact < $clog2(RAW_CHANS)` the compacter emits a word on the last beat of
  each group only (§6);
* in 12-bit packing four input words give three output words (§7.2).

`wptr` increments at edge 5 of the last word, so with `ASYNC_BURST_CLOCK = 0`
`fifo_burst_fill` toggles in the clock in which `m_rxfe_tvalid` presents that word.

### 3.1 Flow control

The four data stages share one ready:

```
iq_bword_ready = 1
  -> data_packer      (& !stall)
  -> data_compacter   (wire)
  -> data_shuffle2    (wire, both stages)
  -> burster_ready -> s_in_ready
```

All their registers load only while it is high, so the chain is a rigid pipeline without
elastic storage. `stall` is high for one clock, when the 12-bit packer writes the flush
word of a burst (§7.2). `s_in_ready` is therefore never low for two clocks in a row while
the stream runs (formal property A2).

---

## 4. Stream control and burster

### 4.1 Start and stop

`rx_stream_cmd` is written by command `0x30` and executed as soon as both
`fifo_burst_timer_rst` and `fifo_burst_rst` are low, as seen in `clk`:

| `rx_stream_cmd` | Name in the RTL | Effect |
|---|---|---|
| 1, 2 | `START_AT`, `START_IMM` | `rx_stream_active ← 1` |
| 3, 4 | `STOP_AT`, `STOP_IMM` | `rx_stream_active ← 0` |

The command is then cleared. The `_AT` and `_IMM` forms behave the same: the module has no
timestamp input, so "at" means "when the timer reset is released".

Two more rules apply to a `0x30` write:

* bit 14 clears `rx_stream_active` in the clock of the write;
* a write while `fifo_burst_rst` is active clears `rx_stream_active` whatever the data is.
  A start command in the same word stays pending and is executed when the reset is
  released.

A stop does not end the burst. Beats already in the chain move on to the RAM. The beat
counter keeps its value, so after the next start the same burst continues and holds
samples from before and after the pause. To begin with a fresh burst, reset the burster
(§4.4).

### 4.2 Burst counter

`fe_cur_sample` counts accepted beats down from `burst_samples_sz`. The beat taken at 0 is
the last one of the burst (`burster_last`) and reloads the counter. A burst is therefore
`burst_samples_sz + 1` beats.

`burst_samples_sz` is copied to the counter at the end of each burst and while
`burster_rst` is high. Write it while the burster is in reset, otherwise the burst in
progress still has the old length.

### 4.3 Throttle

With `burst_throttle = 1` only some bursts are passed on:

1. after `burster_rst`, **one** burst passes;
2. `burst_num_skip + 1` bursts are dropped;
3. `burst_num_send + 1` bursts pass;
4. back to 2.

A dropped burst is consumed at the input (`s_in_ready` stays high) and never enters
`data_shuffle2`. It gets no slot and raises no event: `fifo_burst_skip` does not toggle.

### 4.4 Burster reset

`burster_rst` is set by `rst` and by command `0x30` bit 15. While it is high:

* `fe_cur_sample ← burst_samples_sz`, the throttle state is cleared;
* the valid flags and state of `data_shuffle2`, `data_compacter` and `data_packer` are
  cleared;
* `s_in_ready = 1` and nothing is passed on.

It does not touch the RAM writer or the burst FIFO control. Those belong to
`fifo_burst_rst`.

---

## 5. `data_shuffle2`

Two registered stages select which input lane feeds each output lane.

* **Stage 0, in-pair select** (`fifo_stage0`, `st0_out_`). `cfg_shuffle[i] = 1`: lane `i`
  takes input lane `i ^ 1`. Setting the bit on both lanes of a pair swaps I and Q; on one
  lane it duplicates the other lane.
* **Stage N, pair mux** (`fifo_stageN`, `shuffle_`). Output pair `p` takes stage-0 pair
  `p ^ x`, where bit `j − 1` of `x` is `cfg_shuffle[RAW_CHANS · j + 2p]`, `j ≥ 1`.

All-zero configuration is the identity. With `RAW_CHANS = 4`:

| Bit | Command | Effect |
|---|---|---|
| `cfg_shuffle[3:0]` | `0x10` data[3:0] | lane 0 … 3 takes the other lane of its pair |
| `cfg_shuffle[4]` | `0x11` data[0] | output pair 0 takes pair 1 |
| `cfg_shuffle[6]` | `0x11` data[2] | output pair 1 takes pair 0 |

Every output pair has its own mux, so one input pair can feed several output pairs. That
is what the compacter needs (§6). Two limits follow from the structure:

* both lanes of an output pair come from the same input pair;
* stage 0 works on the input side, so all output pairs that take the same input pair see
  the same in-pair selection.

`fe_shuffle_src()` in `sym/lib/fe_ext_rx_defs.vh` computes the source lane of an output
lane, and `shuffle_from_map` in `sym/lib/fe_ext_rx_tb_lib.v` builds the register value for
a wanted map and reports a map that cannot be realised.

---

## 6. `data_compacter`

`c = cfg_compact`. A beat carries `n = 2^c` active lanes and a RAM word takes
`RAW_CHANS / n` beats.

The compacter does not move lanes. Its output register has one clock enable per lane: on
beat `k` of a group it loads lanes `n·k … n·k + n − 1` **from the same lane positions of
the input**. The shuffle must therefore present the active lanes in every group of `n`
lanes.

Example, `RAW_CHANS = 4`, only channel B (lanes 2, 3) wanted: `cfg_shuffle[4] = 1` copies
pair 1 to both output pairs and `cfg_compact = 1` selects 2 lanes per beat.

| Beat | `s_in_data` pairs | `shuffle_data` pairs | Loaded |
|---|---|---|---|
| 0 | A0, B0 | B0, B0 | pair 0 ← B0 |
| 1 | A1, B1 | B1, B1 | pair 1 ← B1, word `{B1, B0}` goes out |

| `RAW_CHANS = 4`, `cfg_compact` | Lanes per beat | Beats per word |
|---|---|---|
| 0 | 1 (one real stream) | 4 |
| 1 | 2 (one complex channel) | 2 |
| 2 | 4 (two complex channels) | 1 |

The output is valid for one transfer, after the last beat of a group or after the last
beat of a burst, whichever comes first. `m_out_keep` has one bit per lane and marks the
lanes loaded since the previous word, so a burst that ends inside a group gives a partial
word. The next burst starts a new word.

---

## 7. `data_packer`

Converts `RAW_CHANS` lanes into one RAM word of `16 · RAW_CHANS` bits and the lane keep
into byte enables. The format is selected by `cfg_packer`. The examples use
`RAW_CHANS = 4`: a 64-bit word and a 48-bit chunk.

### 7.1 16-bit (`cfg_packer[0] = 0`)

Word = lanes. One word per input word. Two keep bits per lane.

### 7.2 12-bit (`cfg_packer = 2'b01`)

The top 12 bits of every lane are packed back to back: chunk
`P[12i + 11 : 12i] = lane i [15:4]`. Four chunks fill three words. A gearbox with a
residual register (`res_12`) and a 2-bit state builds them:

| State | Word out | `res_12` ← |
|---|---|---|
| 0 | none. `out[47:0] ← P` | – |
| 1 | `{P[15:0], out[47:0]}` | `P[47:16]` |
| 2 | `{P[31:0], res_12[31:0]}` | `res_12[15:0] ← P[47:32]` |
| 3 | `{P[47:0], res_12[15:0]}` | – |

**End of a burst.** The state returns to 0 with the last input word, so every burst starts
at a word boundary.

* Last input in state 0: the half-filled word goes out with a partial keep.
* Last input in state 3: the word is complete.
* Last input in state 1 or 2 with bytes left in `res_12`: the current word goes out, and
  one more word, the **flush** word, follows with the residual and a partial keep. During
  that clock `stall` is high and `s_in_ready` is low. `m_out_last` is set on the flush
  word only.

Simulated, 2 beats of 4 lanes per burst (12 bytes): one full word, then a flush word with
`tkeep = 8'h0f`, and one stalled clock at the input.

With `NO_BACKPRESSURE_12 = 1` there is no stall and no flush word: the residual of a burst
that ends in state 1 or 2 is lost (simulated: the same 12-byte burst writes 8 bytes). Use
it only when the number of words per burst entering the packer is a multiple of 4, or one
more than a multiple of 4.

### 7.3 3 × 16 (`cfg_packer = 2'b11`)

Carries 3 complex channels at 16 bits in the RAM space of 4 channels at 12 bits. Since
6 × 16 = 8 × 12 bits, the gearbox of §7.2 is used unchanged; only the chunk differs: of
every group of 8 lanes, lanes 0 … 5 are taken at 16 bits, lanes 6 and 7 are dropped.

It exists only when `RAW_CHANS` is a multiple of 8, and needs `cfg_compact ≥ 3`. For 16
lanes the lane layout differs from the one of `data_unpacker2` on the TX side (see the
header of `data_packer.v`).

### 7.4 Byte enables and burst size

`m_rxfe_tkeep` is all ones except on the last word of a burst, where it is a prefix that
covers the valid bytes. Bytes per burst, with `n = 2^cfg_compact` lanes per beat and
`B = burst_samples_sz + 1` beats:

| Packing | Bytes per burst |
|---|---|
| 16-bit | `2 · n · B` |
| 12-bit, 3 × 16 | `ceil(1.5 · n · B)` |

RAM words per burst = `ceil(bytes / (2 · RAW_CHANS))`. `fe_burst_bytes()` and
`fe_burst_words()` in `sym/lib/fe_ext_rx_defs.vh` are the reference.

---

## 8. RAM writer and burst FIFO

### 8.1 Slots

The RAM is used as a ring of equal slots, one burst each. A slot is
`cfg_brst_words_z + 1` RAM words. The driver writes "bytes per burst − 1" to command
`0x01`, and the register keeps its upper bits, which is "words − 1".

| Register | Meaning |
|---|---|
| `ram_baddr` | first word of the current slot |
| `brst_cur_wcnt` | words of the current burst written so far |
| `brst_skip` | the current burst is being skipped, latched on its first word |

A word from the packer is registered (`axis_tx_*`) with the address
`ram_baddr + brst_cur_wcnt` and written one clock later. On the last word of a written
burst `ram_baddr` advances by one slot and wraps with the address width. The slot size
does not have to divide the RAM size.

The front end and the scheduler must agree on the slot size: `dma_rxrq_us` has its own
`cfg_brst_words_z`.

### 8.2 Pointers, full and release

Two counters of `BUFFER_SIZE_ADDR − PARAGRAPH_BITS + 1` bits count bursts:

* `wptr`, in `clk`: + 1 on the last word of every written burst (**commit**);
* `rptr`, in `fifo_burst_clk`: + 1 on every `fifo_burst_release`.

```
full               = (wptr − rptr >= cfg_rxclk_total)        in clk
fifo_burst_avail_z =  wptr − rptr − 1                        in fifo_burst_clk
fifo_burst_fill    =  wptr[0]                                in fifo_burst_clk
```

`cfg_rxclk_total` is the number of slots. It must satisfy
`cfg_rxclk_total · (cfg_brst_words_z + 1) ≤ RAM words`; then a committed slot is never
overwritten before it is released (formal property B3). Command `0x02` saturates the value
at `2^(BUFFER_SIZE_ADDR − PARAGRAPH_BITS) − 1`.

Each side sees the other pointer late (§9), which only makes `full` and `avail_z`
pessimistic.

### 8.3 Skip

A burst is written completely or not at all. The decision is taken on its first word: the
burst is skipped when the FIFO is full in that clock.

`brst_skip` is 0 on a first word, so the live `full` decides. `brst_skip` then latches the
decision for the rest of the burst: a release in the middle of a skipped burst does not
turn it into a partial one. `full` cannot rise inside a burst, because `wptr` moves only at
the end of one. The last word clears `brst_skip`.

A skipped burst writes nothing, leaves `ram_baddr` where it is and toggles
`fifo_burst_skip` on its last word.

With the FIFO full and burst N being skipped, the next burst depends on when the release
reaches `clk`:

| Release seen in `clk` | Burst N | Burst N + 1 |
|---|---|---|
| up to the clock before the first word of N + 1 | skipped | written |
| with the first word of N + 1, or later | skipped | skipped |

Simulated with one slot and 4-word bursts, at one word per clock and at one word per two
clocks.

`fe_simple_rx` uses the same rule.

### 8.4 Low watermark

`fifo_burst_mlowmrk` lets the scheduler start a transfer before the burst is complete. It
toggles each time the written part of the current burst passes another chunk:

| `cfg_mlowmrk` | Chunk |
|---|---|
| 0 | 128 bytes |
| 1 | 256 bytes |
| 2 | 512 bytes |
| 3 | 1024 bytes |

The end of the burst does not toggle it; that is reported by `fifo_burst_fill`. A
512-byte burst with 128-byte chunks gives three watermark toggles and one fill toggle
(simulated).

---

## 9. Clock-domain crossings

Built only with `ASYNC_BURST_CLOCK = 1`.

| Signal | Instance | Direction | Method |
|---|---|---|---|
| commands | `cmd_queue` | to `clk` | CDC FIFO, 32 × 32, with output register |
| `wptr` | `rx_to_ul_addr` | to `fifo_burst_clk` | `cc_counter`: 6 LSBs (`PTR_GRAY_BITS`) in Gray code through two-flop synchronisers, upper bits counted again |
| `rptr` | `ul_to_rx_addr` | to `clk` | the same |
| `sig_brst_skip` | `sig_skip` | to `fifo_burst_clk` | toggle, two-flop synchroniser |
| `rts_mlowmrk` | `sig_mlowmrk` | to `fifo_burst_clk` | toggle, two-flop synchroniser |
| `fifo_burst_rst` | `farst_enable` | to `clk` | two-flop synchroniser, starts at 1 |
| `burst_rst_q` | `burst_rst_ack_sync` | to `fifo_burst_clk` | two-flop synchroniser, starts at 1 |
| `fifo_burst_timer_rst` | `farst_rxtimer` | to `clk` | two-flop synchroniser, starts at 1 |
| `rst` | `rst_to_fifo_burst_sync` | to `fifo_burst_clk` | two-flop synchroniser, starts at 1 |

The events are toggles and the pointers send only their low bits, so the receiving clock
must see every change:

* fill, skip and watermark events must each be more than one `fifo_burst_clk` period
  apart. `fifo_burst_fill` is bit 0 of the crossed `wptr`: two commits inside one
  `fifo_burst_clk` period cancel out.
* a pointer may advance by at most 32 inside one period of the receiving clock (§10,
  item 5).

---

## 10. Limits and known issues

Items 1, 5 and 6 were checked in simulation for this document. The others follow
from the RTL.

1. **Burst reset while a burst is open.** `fifo_burst_rst` clears the RAM writer but not
   the burster. If the stream runs through the reset, or was stopped in the middle of a
   burst, the first burst after the reset is the rest of the old one: it has fewer words
   but is committed as a full slot, with stale data behind it. Simulated with 8-word
   bursts: stop after 3 beats of a burst, burst reset, start; the first slot got 5 words.
   Write `0x30` with bit 15 set before the start command. With that write the same
   sequence gives 8 words.
2. **`START_AT` / `STOP_AT`** are the same as the immediate forms. `rx_stream_cmd` values
   5 to 7 stay in the register and do nothing.
3. **Command `0x30` loads all fields.** A plain stop (`0x000004`) also clears
   `burster_rst`, `enable` and `testpattern`.
4. **Throttle.** The first period after `burster_rst` passes one burst, whatever
   `burst_num_send` is. Dropped bursts are not reported to the scheduler.
5. **Pointer crossing.** The receiving side of a pointer follows it while it advances by
   at most 32 (half the Gray range) inside one period of the receiving clock. Simulated on
   `cc_counter` for every start value: 32 back-to-back increments are followed, 33 are
   not. Beyond the limit the receiver misses a wrap of the 6 Gray bits and stays behind.

   For `rptr` the limit is 32 releases inside one `clk` period. `dma_rxrq_us` raises
   `fifo_burst_release` in every `fifo_burst_clk` cycle for as long as the bytes confirmed
   by the mover and not yet released cover a burst, and one confirmation adds one transfer
   request, at most `cfg_max_payload_sz` bytes. A burst shorter than the request therefore
   gives request / burst releases in a row (formal cover on `dma_rxrq_us`: 32-byte bursts,
   128-byte request, 4 releases in a row). 32 in a row would take 16-byte bursts and a
   512-byte request. Simulated with `ASYNC_BURST_CLOCK = 1`: 32 releases in a row are seen
   with `clk` 3, 50 and 500 times slower than `fifo_burst_clk`.

   If the limit is exceeded, the front end sees fewer free slots than there are until the
   next burst reset; no data is overwritten. `fe_simple_rx` crosses its pointers the same
   way.
6. **`NO_BACKPRESSURE_12 = 1`** loses the end of a burst unless the burst length fits
   (§7.2).
7. **3 × 16** needs `RAW_CHANS` to be a multiple of 8 and `cfg_compact ≥ 3`. For
   `RAW_CHANS = 4` the chunk is not driven.
8. **Configuration registers have no reset** (§1.1) and are not shadowed: change them only
   while the burster is in reset.
9. **`DATA_WIDTH`.** The packer takes the top 16 or 12 bits of each lane, and its output
    is `16 · RAW_CHANS` bits wide while the nets around it are declared with
    `DATA_WIDTH · RAW_CHANS`. Only 16 is verified.
10. **`cfg_shuffle` slices** are `RAW_CHANS` bits wide but a command carries 24 data bits:
    for `RAW_CHANS = 32` and more the upper lanes of a slice cannot be set.
11. **`cfg_mlowmrk`** indexes `brst_cur_wcnt` at byte-address bits 7 to 10, which needs a
    RAM word of at most 128 bytes.
12. **Unused.** `data_shuffle2` ignores `STAGE_PIPELINE` (both stages are always
    registered). The tag ports of the three data modules are open. `dma_rxrq_us` does not
    use `fifo_burst_avail_z`.

---

## 11. Programming sequence

1. Reset the burster: `0x30 ← 0x008000`. After `rst` it is already in reset.
2. Write the configuration:
   * `0x00 ←` beats per burst − 1;
   * `0x01 ←` bytes per burst − 1 (§7.4);
   * `0x02 ←` number of slots (§8.2);
   * `0x03`, `0x04`, `0x10 + j`: compaction, packing, routing;
   * `0x20`: throttle, or 0.
3. Give `dma_rxrq_us` the same burst size and start it. It releases `fifo_burst_rst`.
4. Start: `0x30 ←` 2. This also releases the burster. The stream begins when
   `fifo_burst_timer_rst` and `fifo_burst_rst` are both low.
5. Stop: `0x30 ←` 4. Before the next start, repeat step 1 if the burst logic was reset in
   between (§10, item 1).

`ferx_conf`, `ferx_start` and `ferx_stop` in `sym/lib/fe_ext_rx_tb_lib.v` implement this
sequence.

---

## 12. Verification

### 12.1 Formal

`sym/fe_ext_rx/formal/`, `./run_formal.sh`. The harness holds the complete path with a
free configuration (burst size, compaction, any shuffle value, capacity, throttle), a free
source and free stop / start.

Properties: AXI-Stream rules on the three internal links, `s_in_ready` never low twice in
a row, RAM writes of a burst (consecutive addresses, `tlast`, `tkeep`), committed bursts
complete and skipped bursts empty, no write into a committed slot, `fifo_burst_avail_z`,
and a tracked input bit that must appear at the RAM bit the reference mapping predicts.

The harness uses one clock and ties `fifo_burst_rst` to `rst`, so the crossings (§9) and
item 1 of §10 are outside its scope.

All 24 tasks pass on the current RTL. Task names end in the lane count and the packing
mode (`ch8_3x16`: `RAW_CHANS = 8`, 3 × 16).

| Tasks | What | Engine | Bound | Run time |
|---|---|---|---|---|
| `prove_*` (8) | all properties but the tracked bit; RAM of 8 to 32 words, at most 3 bursts | `abc pdr` | none | 2 to 3.5 min each |
| `deep_*` (8) | the same with twice the RAM, at most 7 bursts | `abc pdr` | none | 5 to 36 min each |
| `cover_*` (2) | reachability | `smtbmc bitwuzla` | 40 steps | under 10 s each |
| `data_ch16_16` | tracked bit | `smtbmc bitwuzla` | 40 steps | 1 h 50 min |
| `data_ch8_3x16` | | | | 2 h 15 min |
| `data_ch16_3x16` | | | | 3 h 30 min |
| `data_ch4_16` | | | | 4 h 25 min |
| `data_ch16_12` | | | | 4 h 35 min |
| `data_ch4_12` | | | | 5 h 50 min |

Run times are wall-clock on an AMD Ryzen 9 9950X (16 cores) with a free core for each
task, OSS CAD Suite with Yosys 0.71. Each task is one single-threaded solver process and
`run_formal.sh` runs 8 tasks at a time (`JOBS`), so:

* the complete set takes as long as `data_ch4_12`: about 6 hours;
* the `prove_*` and `cover_*` tasks alone take about 5 minutes:
  `./run_formal.sh $(sby --dumptasks fe_ext_rx.sby | grep -E '^(prove|cover)')`;
* with the `deep_*` tasks, 36 minutes (`deep_ch4_16` is the longest);
* the bounded tasks spend their time in the last steps. `data_ch16_16` reaches step 30
  after 3 minutes and step 35 after 23 minutes; the last five steps take an hour and a
  half;
* the times grow with the load of the machine. With all cores busy with other jobs
  `prove_ch8_16` took 67 minutes and `data_ch4_12` took 7 hours.

### 12.2 Testbench

`sym/fe_ext_rx/run_iverilog.sh`: a reference model checks every RAM write, commit, skip
and the RAM content at release, for 4, 8 and 16 lanes, every packing mode and compaction,
with slow DMA, stop / start and throttling. One clock.

The three configurations run one after the other, 50 seconds in all:

| Configuration | Run time |
|---|---|
| `ch4` | 9 s |
| `ch8` | 9 s |
| `ch16` | 30 s |

Measured on the same machine as §12.1, idle. `./run_iverilog.sh ch4` runs one
configuration.

### 12.3 Simulation for this document

Stage latencies of §3, the flush stall of §7.2, the watermark count of §8.4, the
stream-control rules of §4.1, the skip rule of §8.3 and items 1, 5 and 6 of §10. The
pointer crossing of item 5 is the only part checked with two clocks.
