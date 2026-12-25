# `dma_rxrq_us` receive DMA request scheduler

`dma_rxrq_us` converts receive front-end burst events into transfer commands
for data already in the local RAM FIFO. The front end writes the samples, and
the command bus feeds either the PCIe memory-write mover or the USB endpoint
mover. The scheduler tracks which RAM bursts can be freed and which DMA
buffers can be reported or reused. [RTL](dma_rxrq_us.v),
[top-level wiring](../../hw/usdr_app_generic_us.v).

```text
RX front end ── samples ──> local RAM FIFO ──> PCIe / USB mover
             └─ events ──> dma_rxrq_us ── TCQ commands ──┘
             <── release ──┘          <── TCQ completion ──┘
```

## Configuration and control

All handshakes are sampled on the rising edge of `clk`. `rst` is synchronous
and active high. A DMA word is `2**DATA_BITS` bytes. `BUFFER_SIZE_BITS` is the
log₂ of the local FIFO size in bytes. Transfer addresses omit the low
`DATA_BITS` byte-address bits, and `m_tcq_length` encodes the word count minus
one. Its width is `BUFFER_BURST_BITS + 3 - DATA_BITS` bits, giving a maximum
encodable request of `2**(BUFFER_BURST_BITS + 3)` bytes, 512 bytes with the
default `BUFFER_BURST_BITS = 6`.
`ULTRA_SCALE` selects the distributed RAM implementation and `MEM_TAG` sizes
the TCQ tag ports. The scheduler emits tag zero and ignores `m_tcq_ctag`.

The local write port `s_al_w*` is always ready. Program the configuration
while DMA is stopped. The write group is `s_al_waddr[7:5]`. For the address
tables, `s_al_waddr[4:0]` selects one of 32 destination slots.

| Group | Write data | Meaning |
| --- | --- | --- |
| `0` | `[31:12]` | Destination base address bits `[31:12]`. Bases are 4 KiB aligned. |
| `1` | `[BUFFER_SIZE_BITS-3:DATA_BITS-3]` | DMA words per front-end burst minus one. |
| `2` | `[4:0]` | Front-end bursts per DMA buffer minus one, for 1 to 32 bursts. |
| `6` | `[31:0]` | Destination base address bits `[63:32]` when `DMA_ADDR64 = 1`. Use a `REMOTE_ADDR_WIDTH` above 32 to expose those bits. The default is a 32-bit destination. |
| `7` | `[BUFFER_SIZE_BITS+4:12]` | Last allowed 4 KiB page index within each DMA buffer. Reset allows page zero. Size this for the nominal buffer, including the case where every burst is filled. |

Use matching burst sizes and maximum payload sizes (MPS) in the front end and
the scheduler. `cfg_max_payload_sz` codes `0`, `1`, `2`, and `3` select 128,
256, 512, and 1024 bytes in the scheduling arithmetic. Code `3` needs
`BUFFER_BURST_BITS >= 7` and is not supported with the default. The groups 1
and 2 values must give a DMA buffer of at least two words. See
[Usage limits](#usage-limits).

`axis_control_ready` is tied high. With `axis_control_data[2] = 0`, bit 0
selects start (`1`) or stop (`0`). With bit 2 set, the command sets
`rx_streamingready` while DMA is active. Bit 1 is unused. `rx_dmaactive`
reflects the DMA enable, and the disabled state clears the streaming-ready
flag and reinitializes the DMA progress counters.

### Start, stop and the front-end reset

Start and stop commands are accepted at any time and take effect when it is
safe. `rx_dmaactive` (also `axis_stat_data[30]`) shows the applied state, so
software that must wait for a stop polls that bit.

- **Stop** blocks new requests at once, then waits until nothing is in flight
  before it clears `rx_dmaactive`: no request presented on the TCQ, its
  completion returned, no interrupt pending (`int_valid` and the outstanding
  count) and no USB in-place trailer pending (`inplace_cnf_valid`). A stop
  therefore completes only after the mover and the notification consumers
  take what is in flight. The PCIe interrupt path in
  [usdr_app_generic_us](../../hw/usdr_app_generic_us.v) accepts the RX DMA
  event the cycle after it is raised. On USB, the request and the trailer
  wait for room in the endpoint, so a stop waits for the host to keep reading
  the endpoint.
- **The front-end burst reset** `fifo_burst_rst` is a four-phase handshake
  with the front end, whose burst clock can be much slower than `clk`. The
  front end returns `fifo_burst_rst_ack`, its burst-logic reset state
  registered with the burst state and synchronized to `clk`. After a stop the
  scheduler raises `fifo_burst_rst` once the acknowledgement shows the front
  end left the previous reset, so a short session cannot hide the reset.
- **Start** is latched and applied once the front end has acknowledged the
  reset for seven `clk` cycles, so its fill, skip and watermark toggles are
  back at zero before the burst decoder runs. A start received during a
  pending stop is applied after that stop; a stop cancels a start that is not
  applied yet. With no front-end burst clock, a start waits.

Program the configuration groups only while `rx_dmaactive` is low and no
start is pending.

## Burst accounting and transfers

The burst decoder detects changes on the three front-end event inputs. Each
event is encoded as a toggle. [Burst decoder RTL](bsig_to_burstbuffer.v).

| Signal | Event |
| --- | --- |
| `fifo_burst_fill` | A complete burst was placed in local RAM. |
| `fifo_burst_skip` | A burst position elapsed without data. |
| `fifo_burst_mlowmrk` | Another full MPS chunk in the current burst is available. This lets the scheduler start before the burst or buffer ends. |
| `fifo_burst_release` | Output asserted for each completed local RAM burst the front end can reuse. Consecutive release cycles free successive bursts. |

`fifo_burst_avail_z` is unused. Fill and skip events both advance the burst
position within a buffer. Only filled data consumes RAM and destination
space. A group consisting entirely of skips contributes to the skipped-buffer
count on the next nonempty buffer. It consumes no destination slot and
generates no transfer or notification of its own.

The scheduler issues full-MPS requests while a buffer fills. Once the buffer
ends, the final request can carry the remaining short payload. Each new host
buffer starts at its programmed base, while the local address advances
continuously and wraps at the end of the FIFO. Full-size intermediate requests
and page-aligned destination bases keep requests within 4 KiB pages for
representable MPS values. The page-limit gate checks the page containing the
next request's starting offset. A buffer whose data was all requested before
its ending burst event closes internally with `noop_send`, with no additional
TCQ request.

`m_tcq_valid && m_tcq_ready` accepts the request and advances the local and
remote address cursors. One request is outstanding at a time. The mover returns
one `m_tcq_cvalid` for each accepted request, and `m_tcq_cready` is tied high.
The scheduler accumulates completed words and releases one whole front-end
burst per eligible cycle. The mover's completion governs safe local RAM reuse.
On PCIe it is a local mover signal for a posted Memory Write.
[PCIe mover](../pci/al_ram_to_pcie_memwr.v), [USB mover](../usb/al_ram_to_rx_usbeps.v).

## Buffer lifecycle and status

The four sequence counters wrap modulo 64. The address and fill-progress
tables use the low five bits, and the burst metadata table uses all six.

| Counter | Advances when |
| --- | --- |
| `dbno_inram` | The front end finishes a nonempty DMA buffer. |
| `dbno_xfred` | TCQ accepts the buffer's final request or the scheduler closes it with `noop_send`. |
| `dbno_ntfysent` | `stat_cnf_valid` or an accepted `inplace_cnf_valid` advances the metadata read index. |
| `dbno_confirmed` | `axis_confirm_valid` returns one buffer slot for reuse. |

In PCIe mode, the final TCQ completion or internal close queues an interrupt.
`int_valid && int_ready` consumes one interrupt, and the pending interrupt
count throttles new requests. After consuming the buffer metadata, the event
path asserts `stat_cnf_valid` to advance it. The host returns buffers in
sequence with `axis_confirm_valid`. The 32-slot allocation window blocks
requests to a slot that the host still owns. Both confirmation inputs are
always ready, so their producer is responsible for ordering and counts.

In USB mode (`inplace_cnf_enabled = 1`), requests bypass the host confirmation
window and the scheduler uses `inplace_cnf_valid` in place of interrupts. It
asserts this signal when it schedules the final TCQ request or internal close.
The USB mover uses it to append the buffer metadata as a trailer, or to emit
the trailer alone after an internal close. The `inplace_cnf_ready` handshake
advances the metadata pointer, and a pending trailer gates further scheduling.

The status outputs are live register reads. Their `valid` signals are tied
high and their `ready` inputs have no effect.

| Output | Fields |
| --- | --- |
| `axis_stat_data` | `[5:0]` confirmed, `[13:8]` transfer issued, `[21:16]` filled, `[29:24]` notification advanced. `[7:6]`, `[15:14]`, and `[23:22]` carry `fe_stat[1:0]`, `[3:2]`, and `[5:4]`. Bits 30 and 31 report DMA active and streaming ready, respectively. |
| `axis_fburts_data` | Fill bitmap for the buffer selected by `dbno_ntfysent`. For `B` configured bursts, burst `i` (zero-based) is bit `32 - B + i`. A set bit marks a filled burst. |
| `axis_fbuffs_data` | Bit 31 indicates all configured bursts were filled. Bit 30 is constant one. `[29:24]` is the raw six-bit value `dbno_confirmed - dbno_xfred - 1`. `[23:0]` counts consecutive all-skipped groups immediately before the selected nonempty buffer. |

Bit 29 of `axis_fbuffs_data` is the host slot-availability test in PCIe
mode. It is set while fewer than 32 issued buffers await host confirmation
under the in-order confirmation protocol.

## Formal verification

The harness instantiates the scheduler and burst decoder with a behavioral
distributed RAM model. It models the front end, mover and notification
consumer. The scoreboard counts words reported available, requested,
completed and released. It can select an arbitrary occurrence of a DMA slot
to check request offsets and notification metadata. The destination address
comparison applies when that slot's base has been programmed, including its
high dword in the 64-bit task. [Formal harness](../../sym/dma_rxrq_us/formal/fv_dma_rxrq_us.sv).

The standard tasks use a synchronous burst-clock model with four local burst
slots, a configured MPS of 128, 256 or 512 bytes, arbitrary fill timing and
skips, a single in-order completion per accepted request, and arbitrary
consumer backpressure. They require groups 1, 2 and 7 to be written before
start, with DMA idle for at least three cycles and an empty TCQ. The configured
buffer must hold all of its bursts. For PCIe, the model acknowledges metadata
after accepting its interrupt and returns buffers only after that
acknowledgement. The USB task models the in-place handshake with free `ready`
and disables the two host confirmation inputs. The front-end model drives
its burst reset from `fifo_burst_rst` and returns `fifo_burst_rst_ack`. The
`slow` tasks run its burst logic on an arbitrary slower clock, with 2-flop
synchronizers for the reset, the acknowledgement and the event toggles. The
`stop` tasks let the host stop and start at any time. The model covers
scheduling and buffer accounting. Payload contents and downstream PCIe and
USB framing are outside the shipped task configurations.

| Group | What it checks |
| --- | --- |
| A | Hold valid and TCQ payload stable under backpressure, plus reset, start and front-end session checks. With stop enabled, a stopped DMA has no request presented or awaiting completion and no interrupt or in-place trailer pending. |
| B | MPS and 4 KiB bounds, contiguous FIFO requests over reported words, one request at a time, and the PCIe slot reuse window. |
| C | Request boundaries and remote offsets for the tracked buffer. Only the final request may be short, and the request count is `ceil(buffer words / MPS words)` once all tracked words are requested. |
| D | Buffer counters, fill bitmap, preceding all-skipped count, and all-filled flag. |
| E | Completion before release, prompt release of eligible bursts, interrupt ordering for the tracked buffer, and suppressed interrupts in USB mode. |
| F | Sequence distances fit the 32-entry fill-progress and 64-entry burst metadata tables. |
| G | Progress watchdog for completed buffers under bounded responder delays. Disabled in the default `CHECK = 63` (A–F). |
| H | Experimental refinement invariants relating DUT state and RAM slots to a reference queue. `prove_db4_h` and `kind_db4_h` check H directly. `prove_db4_hb` through `prove_db4_hg` assume H, so their conclusions depend on establishing H. |

### Running the tasks

Run from `sym/dma_rxrq_us/formal` with the OSS CAD Suite on `PATH` (the wrapper
also looks in `/tools/oss-cad-suite/bin`). The tasks use Bitwuzla for bounded
checks and covers, rIC3 for unbounded proofs, and Yices for the k-induction
attempt. [SymbiYosys task file](../../sym/dma_rxrq_us/formal/dma_rxrq_us.sby).

```sh
./run_formal.sh bmc_db4 cover_db4    # select tasks
./run_formal.sh                     # default bounded, cover and group A tasks
./run_formal.sh bugs                # expects assertion failures
./run_formal.sh proofs              # experimental refinement tasks
sby -t dma_rxrq_us.sby prove_db4_a   # run in a temporary work directory
```

The wrapper accepts `JOBS` and `TIMEOUT` (seconds), recreates task directories
and writes `run_formal.log`. Use a named SymbiYosys work directory to keep
`engine_0/trace*.vcd` for counterexamples or cover witnesses.
[Runner script](../../sym/dma_rxrq_us/formal/run_formal.sh).

### Results and coverage

Results from 2026-12-01 on the current sources (deferred stop and front-end
reset handshake). The bounded depths include the start latency after reset:
the DMA can be active from step 10.

| Tasks | Scope and results |
| --- | --- |
| `prove_db4_a` | Unbounded group A PASS for the 128-bit, single-clock, no-stop model. |
| `bmc_db4`, `bmc_db3`, `bmc_db5`, `bmc_usb`, `bmc_a64` | A–F PASS at depth 24 for 128-, 64- and 256-bit words, USB, and 64-bit destination addressing (about 6 minutes each). |
| `bmc_stop`, `bmc_stopu`, `bmc_stops` | A–F PASS with stop and start at any time: depth 24 for PCIe and USB, depth 30 with a slow front-end burst clock. |
| `bmc_stopa` | Group A PASS at depth 32 with 1–2-word bursts, deep enough for stop, start, stop sequences and the restart after them. |
| `cover_db4`, `cover_db5`, `cover_stop`, `cover_stops` | PASS at depth 49. The scenarios include FIFO-full skips, early issue, internal close, multiple requests per buffer and 128/256-byte requests. The stop covers reach a stop while a request waits for `m_tcq_ready`, a start while a stop is pending, and a transfer in a restarted session (step 35, or 47 with the slow clock). |
| Mutation check | Copies of the RTL with one stop safeguard removed each fail a stop task: no wait for the request in flight (`bmc_stop`, step 16), no wait for interrupts (`bmc_stop`, step 18) or for the USB trailer (`bmc_stopu`, step 18), a stop lost in the start cycle (`bmc_stop`, step 11), and a start not cancelled by a later stop (`bmc_stopa`, step 31). |
| `bmcc_db4`, `bmcd_db4` | Depth-49 tasks for C and D with 1–2-word bursts. Saved runs on earlier sources ended before completing the bound. |
| `cover_usb`, `cover_db3`, `cover_b32`, `cover_wrap` | Not rerun. Earlier runs: the USB cover timed out after reaching several scenarios, `cover_db3` has no result, `cover_b32` reached its 32-burst scenario on an earlier harness, `cover_wrap` did not reach its witnesses. |
| H and H-dependent proofs | Experimental. The saved H proof attempts ended without a proof. |

## Usage limits

The scheduler does not check these conditions. Configurations that break them
are unsupported. The formal tasks named in the table drop the matching
environment restriction and show the effect.

| Limit | Task | Effect when violated |
| --- | --- | --- |
| A DMA buffer spans at least two FIFO words. With one burst per buffer (group 2 = 0), a burst has at least two words (group 1 > 0). | `bug1_n1` (fails at step 19) | Two DMA buffers end in consecutive cycles. The fill-progress initialization write replaces the second buffer's length, so that buffer closes internally without its data and the following requests are out of step with the FIFO. Practical burst sizes are far above this. |
| `cfg_max_payload_sz` selects at most `2**(BUFFER_BURST_BITS + 3)` bytes, 512 with the default. Code `3` (1024 bytes) needs `BUFFER_BURST_BITS >= 7`. | `bug2_mps1024` (failed at step 65 on earlier sources) | A 1024-byte request truncates on `m_tcq_length`. Completion accounting still uses the wider internal length, so a local burst can be freed before all its data is read. The shipped PCIe cores advertise at most 512 bytes (7-Series usdr: 256, UltraScale+ xsdr: 512) and USB uses 512, so code `3` is not negotiated. A build with `BUFFER_BURST_BITS = 7` was not verified. |
| At most 31 complete DMA buffers wait for transfer. Size the front-end FIFO to at most 30 bursts. | Harness limit `CAP <= 30`; the standard tasks use `CAP = 4`. | The next in-progress entry aliases an unsent entry in the 32-entry `buf_stats` table. |
