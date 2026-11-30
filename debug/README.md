# Debug tools

Board-independent debug utilities. Board-specific tests (e.g. the usdr
boundary-scan test) stay with their board under `hw/<board>/`.

# PCIe link diagnostics (`pcie_diag.py`)

A read-only script that reads the trace memories of the built-in JTAG
debugger in the 7-series Integrated Block for PCI Express (`pcie_7x` IP,
option *Enable JTAG Debugger*, `ENABLE_JTAG_DBG = TRUE`) and decodes them.
It drives the debugger's JTAG-to-AXI master through the Vivado hardware
manager (`vivado_axi.tcl`, Vivado in batch mode), so it needs a bitstream
built with that option. No probes (`.ltx`) file is needed.

Any 7-series board works: Artix-7 / Zynq 7z012s/7z015 (GTP) and Kintex-7,
Virtex-7, larger Zynq (GTX/GTH). The script takes the first device in the
JTAG chain that has a JTAG-to-AXI core, so other devices (Zynq ARM DAP,
CPLDs, FPGAs without the debugger) are skipped.

```sh
debug/pcie_diag.py                          # ~35 s, mostly Vivado start-up
debug/pcie_diag.py --raw --json pcie.json
debug/pcie_diag.py --simulate x1            # offline, see --help
debug/pcie_diag.py --url host:3121 --hw-target '*210249BAF11D' --device 'xc7k*'
```

Options:

| Option | Meaning |
|---|---|
| `--url` | hw_server to use (default: connect to or start a local one) |
| `--hw-target` | cable filter when several are connected (default: first) |
| `--device` | hw_device filter (default `*`: first device with a JTAG-to-AXI core) |
| `--axi` | hw_axi core when the design has several (default: first) |
| `--gt` | GT type for the reset-trace encoding: `auto` (from the part), `GTP`, `GTX`, `GTH` |
| `--vivado` | Vivado binary (default `$XILINX_VIVADO/bin/vivado`) |
| `--raw`, `--json` | print raw words / save raw and decoded results |

What it reports:

| Section | Source (debugger address) | Meaning |
|---|---|---|
| debugger id | `0x1FFF0..7` | slave type 0x0901, core type 0x0009, test register 0xABCD: the debugger is there and clocked |
| live link status | `0x4000..2` | core lanes, negotiated width, current speed (1 = 2.5, 2 = 5.0 GT/s) |
| PHY reset | `0x2000..1F` | pipe reset state machine path; healthy ends `TXSYNC_DONE -> IDLE` (GTX with TX buffer: `CPLL_PD -> IDLE`); a stuck state names the cause (e.g. `PLLLOCK` / `CPLLLOCK` = GT PLL / REFCLK) |
| receiver detect | `0x3000 + lane*16 + 0..3` | per lane: PHYSTATUS and RXSTATUS of the first 3 detection attempts, slot 3 holds the latest; RXSTATUS 3 = host receiver terminations present |
| LTSSM | `0x1000..`, up to 512 | every state transition since the core's reset, folded where it loops; counts link-ups, L0 -> Recovery, speed changes, drops to Detect, compliance entries |

Then a verdict: link up (with width/speed warnings), link lost, no link
partner (never left Detect), stuck in Polling, or configuration failed.

Things to know:

* By default the debugger runs on the PCIe REFCLK (`sys_clk` through a
  BUFG). Without REFCLK (board on a USB or bench adapter, host off,
  CLKREQ#-gated clock off) every read times out after ~10 s; the script
  stops after the first one and reports `debugger does not answer`.
* The traces restart when the core is reset (`sys_rst_n`, normally PERST#),
  and an FPGA reload restarts them too. A restart moves the write pointer back
  to 0 but leaves the older entries behind it. The script cuts the LTSSM and
  reset traces at the first break in the state chain and reports how many
  older entries it ignored. If the new history repeats the old one exactly,
  there is no break. In that case a trace that ends outside L0 while the core
  reports a live link gives a WARN that the counts include the older session.
  On boards that tie `sys_rst_n` high (usdr), the traces cover the time since
  configuration.
* The LTSSM trace stops advancing after 511 transitions (the last slot keeps
  the latest one), which a board with no link partner reaches in seconds.
* The reset trace encoding depends on the GT: GTP uses
  `<ip>_gtp_pipe_reset.v`, GTX/GTH use `<ip>_pipe_reset.v`. The IP's own
  `draw_reset.tcl` always uses the GTX one and mislabels GTP states. The GT
  type comes from the part name (`--gt` overrides). A trace with transitions
  the chosen state machine cannot make gives a WARN, naming the other
  encoding when the trace fits that one.
* A link at 2.5 GT/s is a WARN only if a speed change (Recovery.Speed) was
  attempted. Otherwise the core or the host is Gen1-only, and that is INFO.
* Receiver-detect reads return the previous read's slot (the output
  register is sampled one clock early), so the script reads each address
  twice; the IP's `test_rd.tcl` does not, and its rxdet dump is shifted.
* There is no per-lane RX electrical-idle signal in the debugger. The LTSSM
  is the stand-in: Detect = no receiver / partner idle, Polling = training
  sets exchanged, Compliance = a lane saw no exit from electrical idle.
* Vivado version: tested with 2025.1 and 2023.2. The script picks the install
  from `XILINX_VIVADO`, so sourcing a version's `settings64.sh` is enough;
  `--vivado` overrides it. The debugger RTL and address map are identical in
  the 2023.2 and 2025.1 `pcie_7x_v3_3` IP.
* Only one tool should use the JTAG cable at a time: close the Vivado
  hardware manager GUI and don't run other JTAG tools at the same time.
* Only the `pcie_7x` (Gen1/Gen2) debugger is decoded; other PCIe cores
  (`pcie3_7x`, UltraScale) are not supported.

## Offline check

`--simulate <scenario>` runs the same decoding against a simulated debugger
with the same read-path quirks: `linkup`, `x1`, `gen1`, `flaky`, `nohost`,
`polling`, `pll`, `noref`, `nodbg`, `gtx` (Kintex-7 x4), `perst` and `perst2`
(trace restarted by PERST#, with and without a visible break).
