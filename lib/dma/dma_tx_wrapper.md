# `dma_tx_wrapper` transmit DMA chain

The transmit chain moves host TX buffers to the DAC. The host posts a buffer
(length and timestamp). The chain reads it from host memory with PCIe Memory
Reads (MRd) into a local TX RAM ring and hands one descriptor per burst to the
front end (FE). The FE plays each burst out at its timestamp. When the FE has
played the last burst of a buffer, the buffer is "aired" and the chain raises
an interrupt. [Wrapper RTL](dma_tx_wrapper.v),
[top-level wiring](../../hw/usdr_app_generic_us.v).

```text
host registers ──> dma_tx_wrapper
                    ├─ circ_dma_tx_engine ── burst request ──> dma_tx_pcie ── MRd (TCQ) ──> pcie_rq_rc_al_mem ── MRd TLP ──> host
                    │        ^                                    ^                               │
                    │        └──────── burst done ────────────────┴──── MRd terminated ───────────┤
                    │                                                                             v
                    │                                                     CplD data ──> TX RAM ring (128 KiB)
                    │                                                                             │
                    └─ descriptors ──> descriptor FIFO ──> fe_simple_tx ── RAM reads ─────────────┘
                             ^                                  │
                             └── burst played, FE RAM pointer ──┴──> DAC samples
```

| Block | Role | Clock |
| --- | --- | --- |
| [`dma_tx_wrapper`](dma_tx_wrapper.v) | Register decode, start / stop sequencing, status | `pclk` |
| [`circ_dma_tx_engine`](circ_dma_tx_engine.v) | 32-slot buffer queue, burst requests, completion bitmaps, descriptors, aired count, interrupt | `pclk` |
| [`dma_tx_pcie`](dma_tx_pcie.v) + [`tag_allocator`](../pci/tag_allocator.v) | Splits a burst into MRds of the max read request size, one burst tag per burst | `pclk` |
| `tag_nodelay_fifo` (in the wrapper) | 16-entry FIFO of MRd terminations from the mover | `pclk` |
| [`pcie_rq_rc_al_mem`](../pci/pcie_rq_rc_al_mem.v) | MRd TLPs on the PCIe RQ interface, CplD data from RC into the TX RAM | `hclk` |
| [`fe_simple_tx`](../fe/fe_simple_tx.v) | Timestamped playout of bursts from the TX RAM | DAC clock (`dac_clk`) |

The TCQ interface between `dma_tx_pcie` and the mover has no clock-domain
crossing, so `hclk` and `pclk` must be the same clock. `app_usdr_pcie` drives
both from `igp_clk`. Descriptors, the FE read pointer, the FE timestamp and the
burst-played events cross to the DAC clock in the top level and in
`fe_simple_tx` when `DAC_ASYNC_CLK` is set.

The usdr configuration is the old-style host interface (`TX_EX_CORE = 0`):
one burst per buffer, a 49-bit timestamp (48 bits plus a "no timestamp" flag)
and no late discard in the DMA (`TIMESTAMP_LATE_DISCARD = TX_EX_CORE`). The
TX RAM is 2^17 bytes, the mover word is `2**DATA_BITS` bytes (`DATA_BITS` 3, 4
or 5 for a 64-, 128- or 256-bit PCIe core), and `PCIE_TAG_BITS = 5`. Unless
noted, addresses and lengths below are in DMA words, and a length field holds
the word count minus one.

## Host interface

### Registers

| Register | Address | Access | Use |
| --- | --- | --- | --- |
| `REG_WR_TXDMA_CNF_L` | 12 | write | Burst length and timestamp high part (old style). While started, stalls until the cores are ready. |
| `REG_WR_TXDMA_CNF_T` | 13 | write | Timestamp low part; the write posts the buffer (old style). |
| `REG_WR_TXDMA_COMB` | 14 | write | Bit 31 = 0: TX DMA control. Bit 31 = 1: timer command to `time_sync` (bits [31:16]). |
| `REG_WR_TXDMA_CFG0` / `CFG1` / `TS_HI` / `TS_LO` | 28–31 | write | New-style buffer description (`TX_EX_CORE = 1` only); the `TS_LO` write posts the buffer. |
| `REG_RD_TXDMA_STAT` / `STATM` / `STATTS` / `STAT_CPL` | 28–31 | read | Status, see [Status registers](#status-registers). |
| `REG_WR_MBUS2_ADDR` / `REG_WR_MBUS2_DATA` | 6 / 7 | write | Indirect bus. An address with bits [9:8] = `2'b10` selects the TX DMA configuration space; bits [7:0] are its word address. |

All register writes share one 32-bit data bus (`axis_csrwr_data`). The buffer
post takes the timestamp low word from that bus in the posting cycle.

### Buffer pages

Through the indirect bus (`MBUS2_ADDR = 0x200 + n`, then `MBUS2_DATA`), the
TX DMA configuration space holds:

| `n` | Data | Meaning |
| --- | --- | --- |
| 0–31 | `[31:12]` | Host page (4 KiB aligned) of buffer slot `n`. A buffer's bursts are read back to back from this address. |
| 32 | bytes | Maximum length of one buffer. Reset value `0x7fff` (32 KiB, the old-software limit). A buffer whose bursts would exceed it is not requested; see [Known RTL limits](#known-rtl-limits). |

The writes are always ready. Write the pages while the DMA is stopped, or at
least while no request can use the slot.

### Control

`REG_WR_TXDMA_COMB` with bit 31 clear:

| Bits | Meaning |
| --- | --- |
| `[1:0]` | `2'b11`: start (from stopped). `2'b00`: stop (from started). |
| `[4:3]` | FE sample format on start: 0 = 1 complex 16-bit channel, 1 = 2 channels, 2 = 4 (`SUPPORT_4CH`), 3 = 8 (`SUPPORT_8CH`). |
| `[8]`, `[9]`, `[10]` | Legacy mute B, mute A and A/B swap, applied on start. |
| `[11]` | Legacy: update the mute and swap flags without start or stop. |

`txdma_nactive` (the inverse of the host start / stop state) resets the FE,
the descriptor FIFO and the DAC-side logic.

### Posting a buffer (old style)

| Register | Bits | Field |
| --- | --- | --- |
| `CNF_L` | `[29:15]` | Burst size in samples minus one (`S`). |
| `CNF_L` | `[30]` | No timestamp: play as soon as possible. |
| `CNF_L` | `[14:0]` | Timestamp bits [46:32]. |
| `CNF_T` | `[31:0]` | Timestamp bits [31:0]. The write posts one buffer of one burst. |

The burst length in words follows from `S` and the format set at start: `S`
words minus one for 2 channels, `S >> 1` for 1 channel, `{S, 1}` for 4 and
`{S, 2'b11}` for 8 channels. `CNF_L` is kept: several `CNF_T` writes post
several buffers of the same size. The timestamp of a buffer is the sample time
of its first sample.

In new style (`TX_EX_CORE = 1`), `CFG0` holds the burst length in bytes minus
one, `CFG1` the samples per burst minus one and, in bits [26:24], the number
of bursts per buffer minus one, `TS_HI` the timestamp high word and the
`TS_LO` write posts the buffer. A buffer can then hold up to 8 bursts, and
bursts that are already late when requested are discarded by the DMA.

### Session

1. Write the buffer pages and, if needed, the maximum buffer length.
2. Start with `COMB = 3` (plus format and flags).
3. Write `CNF_L`. It stalls until both cores have finished their reset
   (a few tens of cycles; see [Start, stop and restart](#start-stop-and-restart)).
4. Post buffers with `CNF_T`, at most 32 not yet completed.
5. Collect one interrupt per aired buffer, or poll `STAT`.
6. Stop with `COMB = 0`.

`CNF_T` is held (not ready) while the chain cannot take the post: the buffer
FIFOs are full (32 buffers posted and not completed), the cores are still in
reset after a start (until the previous session's MRds have drained), or the
circular engine is writing its completion RAM in that cycle (at most a couple
of cycles). The register bus is back-pressured; no post is lost. All register
writes go through one path ([`alwr_demux_axis`](../bus/alwr_demux_axis.v)),
so a held `CNF_T` also holds every register write after it. A `CNF_T` written
while the DMA is stopped is therefore never held: it is taken at once and
dropped.

## Data path

### Buffer queue and burst requests

`circ_dma_tx_engine` keeps four buffer counters, 6 bits wide (the slot is the
counter modulo 32):

| Counter | Advances when |
| --- | --- |
| `posted` | A buffer post is accepted. |
| `requested` | All bursts of the buffer have been requested from `dma_tx_pcie`. |
| `completed` | All bursts of the buffer have been described to the FE. |
| `aired` | The FE reported the last burst of the buffer as played. |

A post enters two FIFOs (32 deep): the request side (length, burst count) and
the completion side (length, samples, timestamp). The request side loads one
buffer at a time, reads its host page, and issues one burst request per burst:
TX RAM address (with a wrap bit, bursts packed back to back in the ring), host
address (page plus offset), length, and the tag `{slot, burst index}`. Each
burst is checked against the maximum buffer length.

### MRds and burst tags

`dma_tx_pcie` splits a burst into MRds of at most the max read request size
(`cfg_max_read_req_size`: 0 = 128 B up to 5 = 4 KiB), cut from the burst start.
All MRds of a burst carry one burst tag from its 32-entry `tag_allocator`; the
tag is returned when the burst is done. Per tag it records the burst's user
tag, whether the last MRd has been issued, and how many MRds have terminated.

Before each MRd it checks the TX RAM ring (data credits): the MRd is issued
only if the ring has room for it plus one max read request, relative to the FE
read pointer (256-byte units). This is the only protection of the ring
against overrun.

### PCIe mover

`pcie_rq_rc_al_mem` turns each TCQ request into one MRd TLP. It allocates its
own PCIe TLP tag per MRd (on 7-series from its own `tag_allocator`; on
UltraScale from the core or the client, `ULTRA_SCALE_CLI_TAG`) and stores the
MRd's end address in the TX RAM and the burst tag under it. So there are two
tag levels: the burst tag (`dma_tx_pcie`, the mover's "user tag") and the TLP
tag (mover, one per outstanding MRd).

The host may answer an MRd with several CplD TLPs, in any order relative to
other MRds. The mover writes each CplD's data to the TX RAM at the MRd's end
address minus the remaining byte count, so fragments land in place. When the
last CplD of an MRd arrives it returns one termination (`m_tcq_cvalid`) with
the burst tag. The 7-series mover allocates the TLP tag and sends DW0 on
`s_tcq_valid` alone, one cycle before the ready handshake, so an MRd must not
be withdrawn once offered.

A completion without data (for example Unsupported Request) also terminates
the MRd; the data is not written and `stat_cpl_nodata` counts it.

### Burst completion and descriptors

Terminations wait in `tag_nodelay_fifo` (16 deep) and are processed one at a
time by `dma_tx_pcie`. When the termination of a burst's last outstanding MRd
arrives (the last MRd has been issued and all its MRds terminated), it reports
the burst done (`rc`) with its `{slot, burst index}` tag. Bursts complete in
any order.

The circular engine sets the burst's bit in the slot's completion bitmap, and
describes bursts to the FE strictly in buffer and burst order: the next burst
is described once its bit is set. A descriptor carries the burst timestamp
(buffer timestamp plus the samples of earlier bursts), the samples minus one
and the length in words minus one. After the last burst of a buffer it clears
the slot's bitmap and advances `completed`.

The completion bitmaps are single-port LUT RAMs: in a cycle in which a burst
done, a buffer done or a buffer post writes them, the descriptor waits.
`m_descr_valid` can therefore drop for a cycle before it is taken; the
descriptor FIFO tolerates this.

### Front end

The descriptor FIFO (32 deep, or a clock-crossing FIFO) feeds `fe_simple_tx`.
The FE takes a descriptor when the TX timer reaches its timestamp (minus the
pipeline advance), or at once for a "no timestamp" burst, and reads the burst
from the TX RAM ring to the DAC. A burst whose timestamp has already passed is
skipped: its RAM words are dropped and the late counter (`fe_late_bursts`)
counts it.

For every burst, played or skipped, the FE reports a burst-processed event
(`proc_idx`). The FE read pointer (`fedma_ram_addr`, 256-byte units) frees
TX RAM ring space for new MRds. The FE timestamp (`fedma_ts`) feeds `STATTS`
and, in new style, the late discard.

### Aired buffers and interrupts

The circular engine counts burst-processed events against a 64-entry FIFO of
"last burst of buffer" flags. On the last burst of a buffer it advances
`aired` and raises `m_int_valid` (interrupt source 1, `dmatx_interrupt`),
held until taken. The host can reuse a buffer slot once it is aired.

## Flow control

| Resource | Limit | Effect when exhausted |
| --- | --- | --- |
| Buffer slots | 32 posted and not completed | `CNF_T` stalls. |
| TX RAM ring | 128 KiB minus one max read request between the requested data and the FE read pointer | No new MRd until the FE has played data (`fifo_full` in `STAT_CPL`). |
| Burst tags | 32 bursts with MRds outstanding | The next burst waits for a tag. |
| Mover TLP tags | 32 MRds outstanding (7-series) | No new MRd. |
| Descriptor FIFO | 32 descriptors ahead of the FE | Descriptors wait; `completed` stops. |
| Aired FIFO | 64 described bursts not yet played | Descriptors wait. |

## Start, stop and restart

The wrapper separates the host state from the core state:

- `txdma_active` is the host start / stop state. It drives `txdma_nactive`
  (FE reset) and `STAT[7]`.
- `txdma_run` holds `dma_tx_pcie` and the circular engine out of reset.

On stop, `txdma_active` falls at once and no new MRd is offered to the mover.
An MRd already offered stays valid until the mover takes it (`tcq_pend`); then
`txdma_run` falls and both cores reset. MRds already taken keep completing
while the cores are in reset; their terminations are drained from
`tag_nodelay_fifo`.

On start, `txdma_active` rises at once, but `txdma_run` rises only once every
MRd of the previous session has terminated (`tcq_inflight == 0`). So no stale
termination or CplD data reaches the new session. Normally this takes a few
microseconds at most. `CNF_L` stalls until both cores are out of reset and
`dma_tx_pcie` has finished its reset sweep (`2**PCIE_TAG_BITS` cycles). A
buffer post is taken only while the circular engine is out of reset.

The circular engine needs no reset of its completion bitmaps: each buffer post
clears the bitmap of its slot. Bits left by a stop in the middle of a buffer
therefore never reach a later buffer.

## Status registers

The status registers are live reads. The `STATM` minimum trackers restart when
`STATM` is read. The fields below are for PCIe mode (`tran_usb_active = 0`);
USB mode reports FE statistics instead.

| Register | Bits | Field |
| --- | --- | --- |
| `STAT` | `[29:24]`, `[21:16]`, `[13:8]` | `posted`, `aired`, `requested` (6 bits each). |
| `STAT` | `[31:30]`, `[23:22]`, `[15:14]` | `completed` bits [5:4], [3:2], [1:0]. |
| `STAT` | `[7]` | DMA started (host state). |
| `STAT` | `[6:3]` | `0`, `1`, TX precharged (first descriptor offered, `tx_streamingready`), USB mode. |
| `STAT` | `[2]` | Maximum buffer length exceeded (`stat_dmareq_ovf`). |
| `STAT` | `[1]` | No MRd outstanding at the mover (all TLP tags free; mover's own tag allocator only). |
| `STAT` | `[0]` | Both cores ready. |
| `STATM` | `[31:24]` | Minimum free burst tags since the last read. |
| `STATM` | `[23:16]` | Minimum TX RAM ring fill since the last read, top 8 bits. |
| `STATM` | `[15:8]` | FE late (skipped) bursts, low 8 bits. |
| `STATM` | `[7:0]` | Bursts discarded late by the DMA (new style only). |
| `STATTS` | `[31:0]` | FE timestamp, low word. |
| `STAT_CPL` | `[31:16]` | Bursts processed by the FE since start. |
| `STAT_CPL` | `[15:8]` | Completions without data (mover). |
| `STAT_CPL` | `[7]` | TX RAM ring full (MRds waiting for FE space). |
| `STAT_CPL` | `[6]` | Maximum buffer length exceeded. |

## Formal verification

The harness instantiates `dma_tx_wrapper` (both cores, the tag allocator and
`tag_nodelay_fifo`) in the usdr configuration, scaled to a 2 KiB TX RAM and 8
burst tags (32 in `bmc_tag32`), with a behavioural LUT RAM model. It models
the host register bus, the PCIe mover and the FE.
[Formal harness](../../sym/dma_tx_wrapper/formal/fv_dma_tx_wrapper.sv).

- **Host**: one register write at a time, at least 2 cycles apart (one 1DW
  MWr), valid and data held until ready. Buffer pages only while stopped.
  Bursts of 1 to 64 words. `CNF_T` only while started and after a `CNF_L`;
  after a restart the `CNF_L` must follow the start, except in the stale
  tasks. Stops only when idle (`stop_idle`) or at any time (`stop_any`).
  In `post_stopped` the host may also write `CNF_T` while stopped.
- **Mover**: `m_tcq_ready` free. Every accepted MRd is terminated exactly
  once, at any later time and in any order, also among the MRds of one burst.
  This is how fragmented and reordered completions appear at this boundary
  (the mover merges the CplD fragments of one MRd). MRds of a stopped session
  keep terminating while the cores are in reset. By default no termination is
  presented during the `dma_tx_pcie` reset sweep.
- **FE**: descriptor ready free; the read pointer advances by any amount
  within the described data; burst-processed events only for descriptors
  already taken.
- **Power-up**: flip-flops and LUT RAMs start at zero (FPGA INIT), except the
  completion bitmaps in the stale tasks, which start arbitrary (bits left by a
  stop).

| Group | What it checks |
| --- | --- |
| A | AXI-S: TCQ valid and fields held until ready; `m_int_valid` and descriptor data held; the internal burst request and buffer post buses held. |
| AD | `m_descr_valid` held until ready. Not in the default set (known to drop, see below). |
| B | MRd rules: length within the max read request, no 4 KiB crossing, contiguous TX RAM addresses, host address = burst address plus offset, the MRds of a burst cover it exactly, burst address = page of its buffer. |
| C | TX RAM ring never overrun past the FE read pointer; no descriptor ahead of the requested data. |
| D | Burst done exactly at the termination of its last MRd, with the right tag; no burst tag reused while in use; tag allocator never overflows. |
| E | A tracked MRd (chosen freely): no descriptor covers its words before its termination. |
| F | A buffer post never enters the circular engine while it is in reset. A `CNF_T` accepted while started enters both buffer FIFOs in that cycle, and nothing else does. A `CNF_T` while stopped is taken at once (dropped), never held. |
| G | Buffer counters: requested − completed ≤ posted − completed ≤ 32. |
| S | Across a stop: an offered MRd is never withdrawn, only an MRd already offered is taken after the stop, and the cores restart with no MRd of the previous session outstanding. |

### Running the tasks

Run from `sym/dma_tx_wrapper/formal` with the OSS CAD Suite on `PATH` (the
runner also looks in `/tools/oss-cad-suite/bin`). Bounded checks use
`abc bmc3` at depth 50, covers use Bitwuzla at depth 60.
[SymbiYosys task file](../../sym/dma_tx_wrapper/formal/dma_tx_wrapper.sby),
[runner](../../sym/dma_tx_wrapper/formal/run_formal.sh).

```sh
./run_formal.sh                  # expected-pass set: bmc*, cover, stop_idle, stop_any, stale_sweep, stale_stop, post_stopped
./run_formal.sh issues           # known open issues, expected to FAIL: descr_hold, early
./run_formal.sh bmc cover        # selected tasks
JOBS=4 TIMEOUT=14400 ./run_formal.sh
```

Depth 50 is not reached in practice: the cost per step grows steeply after
about step 25 (around 30 minutes per step, several hours for the next). A run
that hits `TIMEOUT` reports the deepest step without a counterexample.

### Results and coverage

| Tasks | Scope and results |
| --- | --- |
| `bmc`, `stop_idle`, `stop_any`, `stale_sweep`, `stale_stop` | No counterexample up to step 26 on the current RTL. |
| `bmc_mrrs512`, `bmc_tag32`, `bmc_db4` | No counterexample up to step 43–44, on the RTL before the stop / restart and bitmap changes (`4d51fe2`, `838be6d`); not rerun since. |
| `cover` | PASS. All 12 covers reached, deepest at step 35: burst split into 3+ MRds, MRd terminated before an older MRd of its burst, later buffer done first, TX RAM ring full stall, ring wrap, descriptor, interrupt, and a buffer post held back only by the completion RAM write port (by a burst done at step 17, by a buffer done at step 19), then taken (step 18; after a ring wrap at step 33). |
| `cover_poststop` | PASS. All 16 covers reached: the 12 above, plus a `CNF_T` dropped while stopped (step 1), an MRd taken after the stop (step 11), a termination drained while stopped (step 12) and a second session delivering data (step 26). |
| `post_stopped` | With the host also writing `CNF_T` while stopped. The RTL before the drop-while-stopped change fails at step 1 (`CNF_T` held while stopped); the current RTL passes. |
| Mutants | Three faults injected into the bitmap clear at buffer post are all caught: one buffer FIFO pushed during a stall (group F, step 17), no write-port gating (group C in `stale_sweep`, step 20), descriptor offered in the post cycle (group C in `stale_sweep`, step 9). |

The checks cover the DMA bookkeeping and the handshakes. Payload contents, the
PCIe TLP format, the mover's internals and the FE's timing are outside the
model, and so is the new-style interface (`TX_EX_CORE = 1`) with its
multi-burst buffers and late discard.

## Known RTL limits

| Task or condition | Effect |
| --- | --- |
| `early` | A termination processed during the `dma_tx_pcie` reset sweep (2^`PCIE_TAG_BITS` cycles after start) loses its count update; the burst then never completes, its tag is not freed and TX stalls until the next stop / start. It needs a post right after start without a fresh `CNF_L` and a PCIe round trip shorter than the sweep (32 cycles), so it is not seen in practice. Fails at step 14. |
| `descr_hold` | `m_descr_valid` can drop for a cycle before it is taken (completion RAM write in that cycle). Harmless for the descriptor FIFO. Fails at step 43. |
| Maximum buffer length | If a buffer's bursts exceed the configured maximum, the burst is not requested, `STAT[2]` is set, and the engine stays on that burst until stop. |
| 4 KiB boundaries | `dma_tx_pcie` cuts MRds at the max read request size from the burst start and does not split at 4 KiB boundaries. This is safe with one burst per page-aligned buffer (old style). With several bursts per buffer (new style), a burst that starts off a max-read-request boundary can produce an MRd that crosses 4 KiB. |
| MRd never completed | A restart waits for all MRds of the previous session. If one never terminates (link error), the DMA cannot restart until `rst`. |
| Completion without data | Terminates the MRd without writing its data; the FE plays whatever the RAM holds. Counted in `STAT_CPL[15:8]`. |
| Clocks | The TCQ interface requires `hclk == pclk`. |
