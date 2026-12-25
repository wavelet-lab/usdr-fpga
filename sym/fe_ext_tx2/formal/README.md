# fe_ext_tx2 formal verification

Complete TX path, from descriptor to DAC:

    descriptor -> descr pipes / FIFOs -> data_packeter_rb (RAM read requests)
    RAM (production model: tx_ram_p PIPE_PASSTHROUGH + BRAM)
    -> rb_data_pipe -> data_unpacker2 -> data_expander -> data_shuffle2
    -> elastic FIFO -> data_txsync_out -> DAC

Requires the OSS CAD Suite (`/tools/oss-cad-suite/bin`): sby, yosys, yosys-abc,
yices, rIC3.

    ./run_formal.sh                        # all tasks
    ./run_formal.sh prove_ch8_12 data_ch16_3x16
    ./vcdtab.py <task>/engine_0/trace.vcd '^(arid|f_tx_state)$' 'txsync_out\.state'

## Harness (`fv_fe_ext_tx2.sv`)

The harness plays the driver, as `test_fe_ext_tx.v` / `fetx_conf` do.

* Configuration through the command port, anyconst:
  * packing mode (one per task: 16 / 12 / 3x16);
  * active lanes `FE_CMD_EXPAND` (2..RAW_CHANS; 3x16 uses all lanes);
  * **any** shuffle register values.
* Every descriptor is free:
  * size: any whole number of frames, `MINW`..`2^WL` RAM words;
  * timestamp: timed or "no timestamp";
  * discard flag and RAM address.
* `dac_ready` and `dac_sync` are free, so bursts are played, skipped (late) and
  truncated by the RAM reader in any order.
* `m_proc_idx_ready` is held high, as `circ_dma_tx_engine` does.
* Both clock domains run on one clock. CDC is verified separately in
  `sym/axis_cc_fifo`.

Any non-discard descriptor can be picked as the tracked burst; by symmetry this
covers every burst.

| id | property |
|----|----------|
| A1 | AXI-S on every internal link and the outputs: valid held, payload stable while stalled (descr_time_n, descr_addr_n, descr_time, descr_addr, m_fifo_ar, rbbuff, unpacker, expander, shuffle stage 0, shuffle, buffer, dac, m_proc_idx). |
| B1 | No lost / duplicated beats. At every stage the tracked burst has the exact expected number of beats, `last` only on its final beat, its own tag, the descriptor lbcnt, and the expected lccnt on its last unpacked word. Relaxed once data_txsync_out aborts it. |
| B2 | data_txsync_out takes a time descriptor exactly when a burst starts, only on a burst's first beat, and it is that burst's own descriptor. |
| B3 | No DAC gap inside a played burst. A gap would make data_txsync_out repeat stale data. |
| B4 | No proc_idx notification lost. |
| B5 | The configuration registers hold the programmed values. |
| D1 | (`FV_DATA`) Any bit of any lane of any beat of a played burst equals the RAM bit the reference mapping predicts. The mapping covers unpack mode, expansion and shuffle routing; in 12-bit mode it also checks the zero padding. |

D1 needs only one tracked bit because the TX control path never looks at the
data: every output bit is either a selected RAM bit or a constant. The RAM
returns a background bit `f_bg` everywhere, plus `f_tval` at the predicted
source bit. When `f_tval != f_bg`, any wrong selection shows up at the checked
bit. B1 plus D1 means every DAC sample of a played burst is the right one.

### Parameters (set with `chparam` in the .sby)

| parameter | meaning |
|-----------|---------|
| `RAW_CHANS`, `MODE` | lanes; packing mode |
| `ASYNC` | `ASYNC_CLK` |
| `CMDW` | `DAC_CMD_WIDTH` |
| `WL` | max RAM words per burst = `2^WL` |
| `MINW` | min RAM words per burst |
| `MAXOUT` | max bursts in flight |
| `EXP` | fix `FE_CMD_EXPAND` to this value |
| `KFIX` | one burst size per run |
| `CHK` | mask of enabled property groups |
| `PIDX_FREE` | free `m_proc_idx_ready` |
| `RST_RDY` | `dac_ready` high right after reset |
| `ADDR_FREE` | free descriptor RAM address |

## Issues found

These tasks are expected to fail. Each counterexample was checked against its
trace.

1. **`bug_rst_*` — data_txsync_out, missing reset.**
   * Cause: `time_check_trigger`, `time_check_late` and `tm_late` are not reset,
     and they only update while `m_dac_ready` is high.
   * Trigger: `dac_ready` stays low from reset until the first beat arrives.
     A stale `time_check_trigger = 1` then moves IDLE to BURST while
     `ready_flag = 0`.
   * Effect: the first beat goes to the DAC without being consumed and is sent
     again. The time descriptor is not taken, so the time and data queues stay
     off by one and every later burst plays with the previous burst's timestamp.
   * Fix: reset the three registers. The harness default `RST_RDY = 1` avoids
     the trigger.
2. **`bug_w1_*` — data_packeter_rb, 1-word burst.**
   * Cause: with `bytes - 1 < 2^DATA_BITS`, `m_fifo_arbytes_rem = 0`, so the
     first and only beat goes out without the last flag.
   * Effect: `rem` wraps and the reader requests words through the whole
     address space.
   * Status: harmless only if the driver never queues a 1-word burst.
     Harness default `MINW = 2`.
3. **`bug_tag1_*` — tag aliasing on abort.**
   * Cause: data_txsync_out aborts a late burst by tag (`m_abort_id`), and
     data_packeter_rb truncates its current burst whenever
     `p_brst_id == abort_id`.
   * Effect: once the reader is `2^DAC_CMD_WIDTH` bursts ahead of
     data_txsync_out, the abort truncates a later burst that is on time, and its
     data is lost.
   * Reached with `DAC_CMD_WIDTH = 1` (module default) and `= 2`.
   * Production uses `DAC_CMD_WIDTH = 3`: tags collide only when the reader is
     8 bursts ahead. `lead_ch4_16` reached 3, 4 and 5 bursts ahead, but not 6
     or more through step 41 (8 h). That is bounded evidence, not a proof.
     The module default should be raised.
4. **`bug_pidx_*` — data_packeter_rb, lost notification.**
   * Cause: `m_proc_idx_valid_clk <= 1` on burst completion, without checking
     whether the previous notification is still pending.
   * Effect: one notification is lost — immediately with `ASYNC_CLK = 0`, or
     once the 8-deep CDC FIFO is full with `ASYNC_CLK = 1`.
   * Status: not reachable in production (`circ_dma_tx_engine` ties ready
     high); a requirement on the consumer.

## Results (ch4, 16-bit, unless noted)

| task / property | result |
|-----------------|--------|
| `prove_ch4_16` (A1, B1..B5) | **unbounded PASS**, rIC3, 5 h, reduced space: <= 2 RAM words per burst, <= 2 bursts in flight |
| `pcover_ch4_16` | reduced space is not vacuous: two bursts played, play + skip, tracked burst reaches the DAC, D1 check, proc_idx (all within 30 cycles) |
| A1, B3, B4, B5 | BMC PASS depth 30 |
| B1 beat counts | BMC PASS through step 28 (6 h) |
| B2 time pairing | BMC PASS depth 30 (6.5 h) |
| D1 data | BMC PASS depth 30 (25 min); ch16 3x16 through step 25 |
| `trunc_ch4_16` (16-word bursts, all checks incl. D1) | BMC PASS through step 26 (4.5 h) |
| `tcover_ch4_12` | RAM reader truncation reached at step 25 |
| bug tasks | all four fail with the expected counterexample |

Not yet run: `prove_*` and `data_*` for the other 8 lane / mode combinations,
`async_ch8_12`.

## Notes

* **Run cost.** Bounded runs (smtbmc yices) slow sharply after about 25
  steps, which is where the first data reaches the DAC (about 20 cycles after
  reset).
  * Unbounded `prove_*`: rIC3 on a reduced space. `abc pdr` did not converge
    in 8 h on a slightly larger space (<= 4 words, <= 3 in flight).
  * rIC3 runs a portfolio of about 30 worker processes; run one prove task at
    a time on a 32-core machine.
  * `trunc_*`: bursts of up to 16 words. Shorter bursts are fully requested
    before data_txsync_out can abort them, so the RAM-reader truncation path is
    only reachable with long bursts.
* **sby script.** `opt_clean` after `flatten` is required. Without it,
  `connect -set` cuts the `proc` aliases of the bound `f_*` wires, and the
  burst counters silently run on free inputs.
