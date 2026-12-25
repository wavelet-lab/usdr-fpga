# `lib/`: shared RTL library

Board-independent RTL used by every board in `hw/`. This document describes
the conventions the library follows, the AL register bus, each module, which
module to pick for a given job, and where the testbenches and formal proofs
are.

Related documents:

| Topic | Document |
|-------|----------|
| Repository overview, build, design guidelines | [../README.md](../README.md) |
| Application core that wires the library together | [../hw/usdr_app_generic_us.md](../hw/usdr_app_generic_us.md) |
| RX DMA scheduler | [dma/dma_rxrq_us.md](dma/dma_rxrq_us.md) |
| TX DMA chain | [dma/dma_tx_wrapper.md](dma/dma_tx_wrapper.md) |
| TX front end formal proof | [../sym/fe_ext_tx2/formal/README.md](../sym/fe_ext_tx2/formal/README.md) |

Many modules carry a detailed header comment (ports, formats, limitations).
Where one exists it is the reference; this file only summarizes it.

## Contents

1. [Directory map](#1-directory-map)
2. [General rules](#2-general-rules)
3. [Stream interfaces](#3-stream-interfaces)
4. [The AL bus](#4-the-al-bus)
5. [Which module to use](#5-which-module-to-use)
6. [Module reference](#6-module-reference)
7. [Verification](#7-verification)
8. [Known issues](#8-known-issues)

## 1. Directory map

| Directory  | Contents |
|------------|----------|
| `bus/`     | AL bus muxes, demuxes and the AL-to-RAM adapter; AXI-Stream muxes and register slices; event routing. |
| `cc/`      | Clock-domain crossing: bit synchronizer, counter crossing, dual-clock stream FIFO. |
| `mem/`     | Stream FIFOs, width converters, LUT-RAM and SRL wrappers. |
| `pci/`     | PCIe: BAR access to the AL bus, host-memory write and read movers, event records, MSI, tag allocation. |
| `dma/`     | RX and TX DMA schedulers that drive the movers. |
| `fe/`      | RX and TX sample front ends: bursts, timestamps, packing, channel mapping. |
| `dsp/`     | DC and IQ correction, reconfigurable FIR engine. |
| `dsp_fft/` | 512-point FFT with log-power output, NCO mixer. |
| `usb/`     | USB 2.0 device stack for a ULPI PHY, and its bridges to the AL bus and the sample RAMs. |
| `i2c/`, `rffe/`, `spi/`, `uart/`, `gpio/` | Low-speed peripherals with register-style stream ports. |
| `lfsr/`    | PRBS generator and checker. |
| `misc/`    | Bit counting, clock measurement, timer start control. |
| `xilinx/`  | Xilinx-specific blocks: DSP48 pipelines, PCIe and startup clocking. |

## 2. General rules

The rules for the whole repository are in the
[design guidelines](../README.md#design-guidelines). The points below are the
ones that matter inside `lib/`, with how the existing code applies them.

**Language and files**

- Synthesizable Verilog-2001, one module per file, file named after the
  module. SystemVerilog is used only in `sym/`.
- Start each file with `// SPDX-License-Identifier: CERN-OHL-P` and the
  copyright line, then a comment that describes ports, formats and
  limitations. Several older files still lack the header (see
  [Known issues](#8-known-issues)); add it when you touch them.
- The stream and AL bus macros are in [`hw/axi_helpers.vh`](../hw/axi_helpers.vh),
  the register macros in [`hw/csr.vh`](../hw/csr.vh). Library modules that use
  them include the file by name, so `hw/` must be on the include path.

**Clock and reset**

- Reset is synchronous and active high, named `rst` (`reset` in the USB
  modules). `valid` outputs are low while in reset.
- Usually only the control state is reset. Data registers, LUT-RAM contents
  and SRL contents are not. A module that keeps state in a RAM documents how
  that state is initialized (for example the USB endpoint state is set by
  `SET_CONFIGURATION`, the TX DMA bitmaps are cleared at buffer post).
- `ASYNC_RESET = 1` on the `cc/` modules selects an asynchronous reset for the
  synchronizer flops. Use it only where the destination clock may be stopped.

**Clock-domain crossing**

- Cross domains only through `cc/`. `synchronizer` is the only place with the
  `ASYNC_REG` attribute.
- A module that may or may not span two clocks takes a parameter
  (`ASYNC_CLK`, `ASYNC_BURST_CLOCK`, `CLK_CC`) and instantiates
  `axis_opt_cc_fifo`, which becomes plain wires when the clocks are the same.

**Vendor primitives**

- Xilinx primitives live in `xilinx/` and in the board tops. The exceptions
  are the memory wrappers `mem/ram_sxp.v` (LUT RAM) and `mem/srl_ra.v` (SRL).
  Use these wrappers instead of instantiating RAM or SRL primitives.
- `ULTRA_SCALE` (0 = 7-series, 1 = UltraScale+) selects the primitive family
  and the PCIe interface style. Pass it down unchanged from the top.
- Vivado IP cores used from the library: `xfft_0` (`dsp_fft/rxdsp_fft.v`),
  `cordic_0` (`dsp/rx_dsp_chain.v`, `dsp_fft/nco_mixer.v`), `blk_mem_gen_usb`
  (`usb/usb2_ulpi_usbeps.v`). Their `.xci` files are in `hw/<family>/ip/`.
- A new primitive needs a simulation model in `sym/xilinx/`.

**Simulation and formal defines**

- `SYM` is defined by the testbenches. Under `SYM`, `ram_sxp` uses the
  behavioural model `sym/lib/ram_sxp_sym.v`, `xilinx_pcie_mmcm.v` is empty,
  some USB timers are shortened or disabled, and the FIR engine adds
  self-checks.
- `FORMAL` guards properties embedded in the RTL (`axis_fifo_trd`). All other
  properties are in the harnesses in `sym/<module>/formal/`.

**Naming**

| Pattern | Meaning |
|---------|---------|
| `s_*` | Slave port: the module receives requests or data. |
| `m_*` | Master port: the module sends requests or data. |
| `sn_*`, `mn_*` | A vector of N ports packed into one bus, port 0 in the low bits. |
| `cfg_*` | Quasi-static configuration. May come from another clock domain; change it only while the logic is idle. |
| `stat_*` | Status for readback. |
| `*_z`, "z-format" | The value is the count minus one (`length`, `*_zsz`). |
| `DATA_BITS` | log2 of the bytes per bus word: 2 = 32-bit, 3 = 64-bit, 4 = 128-bit, 5 = 256-bit. `DATA_WIDTH = 8 << DATA_BITS` is derived; do not override it. |
| `tcq`, `tcq_c` | Transfer command queue to a data mover, and its completion. |
| `*_tag`, `*_id` | Opaque value returned with the response or completion. |

Addresses on buses are byte addresses with the in-word bits removed, so a port
is declared `[ADDR_WIDTH-1:DATA_BITS]`.

## 3. Stream interfaces

Every data path uses a valid/ready handshake with AXI-Stream rules:

- A transfer happens on a clock edge where `valid && ready`.
- Once `valid` is high, the source holds `valid` and the payload stable until
  the transfer.
- `valid` must not wait for `ready`. `ready` may depend on `valid`.

Signal names are `<port>_valid`, `_ready`, `_data`, `_last`, `_keep`, `_user`,
`_id`, `_tag`. PCIe and generic stream ports use the `t` prefix (`tvalid`,
`tdata`, ...). Declare the wires with ``DEFINE_AXIS_*_PORT`` and connect them
with ``AXIS_*_PORT_CONN`` from `hw/axi_helpers.vh`.

Deviations exist, and each is deliberate. Check the module header before you
connect one of these to something that assumes strict AXI-Stream:

| Kind | Where | Behaviour |
|------|-------|-----------|
| Strobe only, no `ready` | DSP modules (`iq_corr`, `dsp_dc_corr`, `dc_estimator`, FFT path), `usb2_phy_chirp` RX, `axis_i2c_sphy` RX, `simple_uart_rx`, RX front-end RAM write port | The consumer must take every beat. |
| Always ready | `cfg`/command ports such as `event_router.s_cer`, `time_sync`, `axis_gpio`, `dma_rxrq_us` control | The write is never stalled. |
| `ready` used as a request | `alrd_mux_axis.sn_readback_ready` | `ready` is raised first and the register owner answers with `valid`. A read can therefore have a side effect in the owner. |
| `ready` is a one-cycle pulse | `al_ram_to_pcie_memwr.s_tcq_ready`, `dma_tx_pcie.s_rq_ready`, `al_spi_memory.s_ready` | The request fields are used while it is presented; hold them until the pulse. |
| `valid` may drop without a transfer | `axis_cc_fifo` with `RX_VALID_PIPELINE_S = 1`, `circ_dma_tx_engine.m_descr`, `axis_mux_simple` output data | Only for timing-critical places, with a consumer that tolerates it. |
| Toggles | RX front end to `dma_rxrq_us` (`fifo_burst_fill`, `_skip`, `_mlowmrk`) | Each change of level is one event. The toggles need the reset handshake described in [dma_rxrq_us.md](dma/dma_rxrq_us.md). |

Combinational paths matter for timing closure. A plain mux or demux in `bus/`
is combinational from input to output in both directions. Add an
`axis_opt_pipeline` where a path must be cut (see
[section 5](#5-which-module-to-use)).

## 4. The AL bus

The AL bus is the register and memory access bus of the design: a simplified
AXI4-Lite made of three independent streams. The reference description is the
header of [`bus/alrdwr_to_bram.v`](bus/alrdwr_to_bram.v).

### Channels

| Channel | Signals | Direction | Content |
|---------|---------|-----------|---------|
| Write `w` | `waddr`, `wdata`, `wvalid`, `wready` | master to slave | Address and data in the same beat. |
| Read address `ar` | `araddr`, `arvalid`, `arready`, optional `arid` | master to slave | Address of one word. |
| Read data `r` | `rdata`, `rvalid`, `rready`, optional `rid` | slave to master | Data, with the `arid` of its request. |

Rules:

- Each channel follows the stream rules of section 3.
- There is no write response. The `w` handshake is the completion of a write.
- One transfer is one word. There are no bursts and no byte strobes; a master
  that needs several words issues several transfers.
- Addresses are byte addresses without the in-word bits:
  `[ADDR_WIDTH-1:DATA_BITS]`.
- Read responses return in request order. Several reads may be in flight if
  the slave supports it. `id` is not used for reordering: a mux uses it to
  route the response back, and a master may use it as a tag (for example
  "last read of this request").
- The `w` and `ar` channels are independent, so their relative order is set by
  the slave. A master that needs read-after-write ordering waits for the `w`
  handshake before it issues the read.
- A slow slave stalls the bus. There is no timeout and no error response.

### Macros

```verilog
`DEFINE_ALRDWR_AXIS(csr, ADDR_WIDTH - 2, 32);     // wires csr_w*, csr_ar*, csr_r*
`DEFINE_ALRDI_AXIS(rb, ADDR_WIDTH - 2, 32, 1);    // read channels with a 1-bit id

some_slave u (
    `AXIS_ALRDWR_CONNECT(s_al, csr)               // .s_al_waddr(csr_waddr), ...
);
some_mux m (
    `AXIS_ALRDWR_VCONNECT_2(mn_al, mem, csr),     // vector port: { mem, csr }
    ...
);
```

`ALWR` is the write channel, `ALRD` the two read channels, `ALRDI` the read
channels with `id`, `ALRDWR` all three. The address width argument is the
number of address wires, `ADDR_WIDTH - DATA_BITS`.

### Two uses

The same three channels serve two purposes:

1. **Register bus.** 32-bit data, 12-bit byte address in
   `usdr_app_generic_us`. Masters are `axis_pcie_to_al_us` (PCIe BAR) and
   `usbeps_al_bridge` (USB endpoint 1). `alrdwr_demux_addr` splits the address
   space, and `alwr_demux_axis` / `alrd_mux_axis` turn the register block into
   one stream per register.
2. **RAM access port.** The sample RAMs and the USB endpoint RAM are reached
   through `alrdwr_to_bram`, with the data width of the RAM (32 to 256 bits).
   The data movers (`al_ram_to_pcie_memwr`, `al_ram_to_rx_usbeps`,
   `usb_fe_axis_tx`, `al_spi_memory`) are AL read masters that issue reads
   ahead of the data they consume and mark the last read with `arid`.

### Registers as streams

A control and status register (CSR) is a pair of 32-bit streams:

- A write gives the owner one `valid` beat on `axis_wr_<name>` and waits for
  its `ready`.
- A read takes one beat from `axis_rd_<name>`.

So a register access can start an action (an SPI transfer), pop a FIFO (the
UART), or be stalled by a busy owner. Peripheral modules expose exactly these
stream ports and do not see addresses. The macros ``CSR32_WR``, ``CSR32_RD``,
``CSR32_RDWR`` and ``CSR32_RD_CONST`` in `hw/csr.vh` declare the streams and
attach them to the demux vectors. The register map of the application core is
in [usdr_app_generic_us.md](../hw/usdr_app_generic_us.md#csr-map).

### AL bus building blocks

| Module | Function | Timing | Notes |
|--------|----------|--------|-------|
| `alwr_mux` | N write masters to one | Combinational | Fixed priority, lowest index first, no lock. Winner index on `m_al_wid`. |
| `alrd_mux` | N read masters to one | Combinational | Fixed priority, lowest index first. The index goes out as `arid` and routes the response by `rid`. |
| `alrdwr_demux_addr` | One master to N slaves by address | `w`, `ar` combinational; `r` optional register | Slave `i` matches when `(addr & ADDR_MASK[i]) == ADDR_COMP[i]`; lowest matching index wins. An unmatched address goes to the last slave, to avoid a deadlock. |
| `alwr_demux_axis` | Write channel to one stream per register | Combinational | The word address selects the stream. |
| `alrd_mux_axis` | Read channels from one stream per register | 0 to 2 cycles (`PIPELINE_ADDR`, `PIPELINE_DATA`) | Reads `INVALID_DATA` (`0xffffffff`) for an address beyond `ADDR_TOTAL`. |
| `alrdwr_to_bram` | AL slave on a single-port RAM | Read latency `BRAM_STAGES` = 0, 1, 2 | Pipelined reads, strict read or write priority (`RD_PRIO`). Formally verified. |
| `address_selector` | Address decoder used by the demux | Combinational | Up to 32 mask/compare entries. |

## 5. Which module to use

### Cutting a timing path

| Need | Use |
|------|-----|
| A register stage that may be removed by a parameter | `axis_opt_pipeline`, `PIPELINE = 1`. `ready` stays combinational. |
| Also register `ready` (cut the path in both directions) | `axis_opt_pipeline` with `PIPELINE = 1, REG_READY = 1`, or `axis_fifo_trd` directly. Two slots, full throughput. |
| The cheapest stage in a chain that always moves together | `axis_opt_pipeline` with `PIPE_PASSTHROUGH = 1`. The stage freezes whenever the output is not ready, even when it is empty. |
| A fixed-latency pipeline that tracks an external memory | `axis_pipeline_mover`. `move_valid` advances the external pipeline in step. |

### Buffering

| Need | Use |
|------|-----|
| FIFO of 16 to 256 words, same clock | `axis_fifo` (SRL based, small). |
| Send a packet only when it is complete (no gaps inside a TLP) | `axis_fifo_pkt`. Keep `ALLOW_ON_FULL = 1` unless every packet fits. |
| Two-word skid buffer | `axis_fifo_trd`. |
| Small RAM with combinational read | `ram_sxp`, up to 256 entries. |
| Delay line, loadable ROM, shift register with a tap | `srl_ra`. |
| Wider or narrower stream by an integer factor | `axis_expand`, `axis_shrink`. They have no `last`. |

### Crossing clock domains

| Need | Use |
|------|-----|
| One slow or quasi-static bit | `synchronizer`. |
| A counter or pointer | `cc_counter` (Gray code). `CC_LOW_SKIP` drops low bits that the other side does not need. |
| A stream | `axis_cc_fifo`. |
| A stream where the two clocks may be the same net | `axis_opt_cc_fifo` with `CLK_CC` set from the parent's `ASYNC_*` parameter. |
| A rare single-word event | `axis_opt_cc_fifo` with `CLK_CC = 1, DEEP = 0` (toggle handshake, one word per round trip). |
| Bulk data | A dual-clock block RAM, with the pointers crossed by `cc_counter` (as the sample RAMs and the USB endpoint RAM do). |

### Merging and arbitration

| Need | Use |
|------|-----|
| Packet streams to one output (PCIe RQ) | `axis_mux`. Locks on a packet until `tlast`. Fixed priority. |
| Single-beat streams | `axis_mux_simple`. No lock; see the note in section 3. |
| Priority encoder, first set bit | `ctz_clz`. |
| Interrupt or event sources to a numbered stream | `event_serialzer`, then `event_router`. |

All arbiters in the library use fixed priority with the lowest index first.
None is round-robin, except the USB front ends with `RR_PRIO = 1`. Put the
source that must not starve on the lowest index.

### Host links

| Need | PCIe | USB 2.0 |
|------|------|---------|
| Register access (AL master) | `axis_pcie_to_al_us` | `usb2_core` (`usbeps_al_bridge`, endpoint 1) |
| RX samples: RAM to host | `al_ram_to_pcie_memwr` | `al_ram_to_rx_usbeps` (endpoint 3 IN) |
| TX samples: host to RAM | `pcie_rq_rc_al_mem`, driven by `dma_tx_wrapper` | `usbeps_tx_deframer` in `usb2_core` (endpoint 3 OUT) |
| Events to the host | `pcie_notification_gen_us`, then `pci_msi_intrrupt` | Event words on endpoint 2 IN |
| RX transfer scheduling | `dma_rxrq_us` for both links | |

The PCIe modules support the 7-series 64-bit TLP interface and the
UltraScale+ CQ/CC/RQ/RC interfaces at 128 and 256 bits. `axis_pcie_to_al_us`
also supports 512 bits.

### Sample front ends

`usdr_app_generic_us` selects the front ends with the macros `FE_RX_IPCORE`
and `FE_TX_IPCORE` (defaults `fe_simple_rx`, `fe_simple_tx`). The parameter
`TX_EX_CORE` must agree with the TX choice, because the descriptor format
differs.

| Module | Use it when | Formats |
|--------|-------------|---------|
| `fe_simple_rx` | Up to 2 complex channels, 64-bit RAM word. Also provides the FFT mode. Used by every board. | 8, 12, 16 bit; log-power FFT |
| `fe_ext_rx` | Any number of lanes (`RAW_CHANS`), runtime channel mapping. Not used by a board yet. | 16, 12 bit; 3x16 |
| `fe_simple_tx` | Up to 4 lanes, 16-bit samples only. | 16 bit |
| `fe_ext_tx2` | Any number of lanes, 12-bit packing, channel mapping, late bursts dropped in the DMA. Used by the uSDR builds and xSDR. | 16, 12 bit; 3x16 |

### Peripherals

| Need | Use |
|------|-----|
| I2C from one command register (existing host software) | `axis_i2c_dme_wrapper` |
| I2C from your own logic | `axis_i2c_smaster` |
| MIPI RFFE from one command register | `axis_rffe_wrapper` |
| MIPI RFFE from your own logic | `axis_rffe_smaster` |
| SPI device with a fixed word size and clock | `axis_spi_wrapper` |
| SPI with runtime divider, chip select and word size | `axis_spi_ext_wrapper` |
| SPI with tagged or multi-word transfers from your own logic | `axis_tag_spi` |
| Configuration flash | `al_spi_memory_wrapper` (host ABI) on `al_spi_memory` |
| UART with FIFOs behind one register | `simple_uart_trx_axisfifo` |
| GPIO with alternate functions | `axis_gpio` |

## 6. Module reference

"Formal" and "TB" mark modules with a harness or a testbench in `sym/`
(section 7).

### `bus/`

| Module | Description | Verification |
|--------|-------------|--------------|
| `address_selector` | Mask/compare address decoder. | |
| `alrd_mux`, `alwr_mux` | AL read and write channel muxes. | |
| `alrdwr_demux_addr` | AL demux by address. | |
| `alwr_demux_axis`, `alrd_mux_axis` | Register block: one write stream and one read stream per register. | |
| `alrdwr_to_bram` | AL slave to a single-port RAM with 0, 1 or 2 cycles of read latency. | Formal |
| `axis_mux` | Packet stream mux with `tkeep`, `tlast`, `tuser`. | |
| `axis_mux_simple` | Combinational single-beat mux. | |
| `axis_opt_pipeline` | Optional register slice in four styles (section 5). | |
| `axis_pipeline_mover` | Valid/data pipeline of `DEEP` stages with a shared advance enable. | |
| `event_serialzer` | Event `valid` bits to an event number stream, lowest bit first. | |
| `event_router` | Routing table: event number to a bus, a mapped number and user bits. Configured by one register write: `[4:0]` event, `[15:8]` mapped number, `[19:16]` bus (15 = drop), `[25:20]` user. | |
| `event_fifo_gen` | Builds an event packet: a header (`[31:16]` sequence, `[15:12]` words - 1, `[11:6]` aux, `[5:0]` event), then up to 4 words read over an AL read master. Then confirms the event number. | |
| `event_deserialzer` | Event number stream back to per-event `valid` bits. | |

The event path as a whole is described in
[usdr_app_generic_us.md](../hw/usdr_app_generic_us.md#10-events-notification-and-interrupts).

### `cc/`

| Module | Description | Verification |
|--------|-------------|--------------|
| `synchronizer` | N-flop bit synchronizer (`SYNC_STAGES >= 2`). | |
| `cc_counter` | Counter in one domain, Gray-coded copy in the other, about 4 clocks behind. With `GRAY_BITS < WIDTH` the upper bits are rebuilt from wraps, so the receiving clock must see every wrap. | |
| `axis_cc_fifo` | Dual-clock stream FIFO on LUT RAM. `DEEP` is a power of two, at most 256. `s_rx_tready` is registered by default and is low for one cycle after reset. | Formal, TB |
| `axis_opt_cc_fifo` | Selects `axis_cc_fifo`, a toggle handshake, a same-clock `axis_fifo`, or wires. | |

### `mem/`

| Module | Description | Verification |
|--------|-------------|--------------|
| `ram_sxp` | LUT RAM, synchronous write, combinational read. `MODE_SDP = 1` separate read address, `0` single address. Address width up to 8. No initial contents. | TB |
| `srl_ra` | Shift register with an addressed tap and an output register. Depth 16, or 32 to 256 in steps of 32. Width up to 512. `IN_WIDTH < WIDTH` gives cyclic loading for ROM use. | |
| `axis_fifo` | FIFO on `srl_ra`. `EXTRA_REG = 1` registers the output and adds one word of capacity. `fifo_used` is approximate; use `fifo_full` and `fifo_empty` for exact tests. Reset empties the FIFO but cannot restore preloaded contents (`INIT_*`). | Formal, TB |
| `axis_fifo_pkt` | Store-and-forward FIFO on `axis_fifo`. | Formal, TB |
| `axis_fifo_trd` | Two-slot FIFO with registered `ready` and `valid`. | Formal |
| `axis_expand`, `axis_shrink` | Width converters, first word in the low bits. | Formal, TB |

### `pci/`

| Module | Description | Verification |
|--------|-------------|--------------|
| `axis_pcie_to_al_us` | PCIe target: memory read and write TLPs on a BAR become AL transfers, one per DW; read data returns as one completion. First BE must be `0xF`. | Formal |
| `al_ram_to_pcie_memwr` | Host-memory write mover: one `tcq` request reads a block from local RAM over AL and sends one MemWr TLP. The caller keeps the request within the max payload size and a 4 KiB page. | Formal |
| `pcie_rq_rc_al_mem` | Host-memory read mover: one `tcq` request becomes one MemRd; completion data is written to local RAM. Handles split and out-of-order completions. Completion status is not checked. | |
| `pcie_notification_gen_us` | Writes each event as a 16-byte record into a ring in host memory, then requests an interrupt. | Formal |
| `pci_msi_intrrupt` | Interrupt number stream to the MSI request port of the PCIe core. No legacy INTx. | |
| `tag_allocator` | Free list of PCIe tags in an `axis_fifo`. Fills itself after reset, then raises `core_ready`. | |

The transfer command interface (`tcq`) is shared by the movers:

| Field | Meaning |
|-------|---------|
| `laddr` | Local RAM word address. |
| `raddr` | Host address, in words of the data bus. |
| `length` | Words minus one. |
| `tag` | Returned with the completion on `tcq_c`. |

### `dma/`

| Module | Description | Verification |
|--------|-------------|--------------|
| `dma_rxrq_us` | RX scheduler: turns front-end burst events into `tcq` requests, releases RAM bursts, tracks host buffers. See [dma_rxrq_us.md](dma/dma_rxrq_us.md). | Formal |
| `bsig_to_burstbuffer` | Decodes the three front-end toggles into buffer fill and burst status. Part of `dma_rxrq_us`. | |
| `dma_tx_wrapper` | TX DMA: host register interface, stop and restart sequencing, the two engines below. See [dma_tx_wrapper.md](dma/dma_tx_wrapper.md). | Formal |
| `circ_dma_tx_engine` | Circular queue of posted host buffers; requests bursts, hands descriptors to the front end in order, counts played buffers. | With the wrapper |
| `dma_tx_pcie` | Splits a burst request into MemRd requests of at most the max read request size. | With the wrapper |

### `fe/`

RX chain inside `fe_ext_rx`:

```text
samples -> burster -> data_shuffle2 -> data_compacter -> data_packer -> RAM write
```

TX chain inside `fe_ext_tx2`:

```text
descriptor -> data_packeter_rb -> RAM read -> data_unpacker2 -> data_expander
           -> data_shuffle2 -> 4-word FIFO -> data_txsync_out -> DAC
```

| Module | Description | Verification |
|--------|-------------|--------------|
| `fe_simple_rx` | RX front end, 4 lanes, 64-bit RAM word, inline packing, FFT mode through `rxdsp_fft`. Always instantiates the `xfft_0` IP. | |
| `fe_ext_rx` | RX front end for `RAW_CHANS` lanes. Commands are `{8-bit address, 24-bit data}`. A full RAM skips whole bursts; there is no backpressure to the ADC. | Formal, TB |
| `fe_simple_tx` | TX front end in one state machine. Format, mute and swap come from ports. | |
| `fe_ext_tx2` | TX front end as a pipeline of the stages above. Descriptor carries the RAM address and a discard flag. | Formal |
| `data_shuffle2` | Lane mapping: I/Q swap per lane, then a mux per I/Q pair. Zero configuration is identity. | In the front ends |
| `data_shuffle` | Older swap network. Not used. | |
| `data_compacter` | RX: gathers `2^n` beats of the active lanes into one full word. | Formal, TB |
| `data_expander` | TX: splits one word into `2^n` beats for the active lanes. Needs the lookahead outputs of `data_unpacker2`. | Formal, TB |
| `data_packer` | RX: 16-bit, 12-bit (4 words in, 3 out) and 3x16 packing. | Formal |
| `data_unpacker2` | TX: the reverse (3 words in, 4 out). | Formal |
| `data_packeter_rb` | TX: turns a burst descriptor into RAM read requests; reports finished bursts and the read pointer to the DMA. | In `fe_ext_tx2` |
| `data_txsync_out` | TX: owns the sample timer, starts each burst at its timestamp, drops late bursts, outputs zeros between bursts. | In `fe_ext_tx2` |

The 3x16 mode carries 3 channels of 16 bits in the space of 4 channels of 12
bits. The lane layouts of `data_packer` and `data_unpacker2` differ for 16
lanes; see their headers.

### `dsp/`

All DSP modules use `valid` strobes without backpressure unless noted.

| Module | Description | Verification |
|--------|-------------|--------------|
| `dc_estimator` | Sums each channel over a window and latches the raw sum for readback. | |
| `dsp_dc_corr` | Subtracts the average of the previous window of `2^AVG_BITS` samples. Latency 1. | |
| `iq_corr` | IQ imbalance correction, a 2x2 real matrix. Latency 2. No saturation. | TB (`sym/usdr_iqimb`, through the uSDR chains) |
| `reconf_dsp_fir` | Microcoded FIR engine: `STAGES` tiles, each with a 32-instruction program. Valid/ready in and out. | Formal (muxes), TB |
| `reconf_dsp_elem` | One tile: three delay lines and one DSP48 per channel. | With `reconf_dsp_fir` |
| `rx_dsp_chain` | Older single-channel RX chain (DC correction, CORDIC mixer, FIR). Not elaborated in the current uSDR top. | |

`reconf_dsp_fir` implements cascaded decimators or interpolators depending on
the loaded program. An instruction is 40 bits: coefficient (18), two delay
line addresses (5 + 5), C line address (4), four FIFO control bits, bypass,
operation (2), loop. The program is shifted in serially: each `cfg_valid`
shifts `CFG_WIDTH / STAGES` bits into every stage. `rst` does not clear the
program. With `BACKPRESSURE = 0` (RX) a blocked output is dropped and flagged
on `alarm_ovf`; with `BACKPRESSURE = 1` (TX) the pipeline stalls.

The engine is described in [dsp/reconf_dsp_fir.md](dsp/reconf_dsp_fir.md). Programs are
built by the microcode compiler in `tools/firc/`, see
[tools/firc/doc/firc.md](../tools/firc/doc/firc.md).

### `dsp_fft/`

| Module | Description |
|--------|-------------|
| `rxdsp_fft` | Window, 512-point FFT (`xfft_0`), log power. Output is a RAM write stream of 16-bit bins. Channel A only. |
| `fft_log_power_calc` | Power, then approximate log2 with a 256-entry ROM (`log2rom_d256.data`). Output `{6-bit exponent, 10-bit fraction}`. |
| `calc_pwr` | `re^2 + im^2`, latency 3. Not used. |
| `nco_mixer` | Phase accumulator and CORDIC rotation. Not used. |

The `.data` files are read with `$readmemh` and must be on the search path of
the tool.

### `usb/`

```text
usb2_core                       system clock
 +- axis_fifo                   endpoint 1 OUT buffer
 +- usbeps_al_bridge            AL master
 +- usbeps_tx_deframer          TX samples to RAM and burst descriptors
 +- usb2_ulpi_usbeps
     +- usb2_phy_chirp          ULPI clock: link layer, speed detection, CRC
     +- usb2_tran_if            ULPI clock: transactions, hardware enumeration
     |   +- usb_rom_descriptors
     +- blk_mem_gen_usb         dual-clock RAM with the endpoint rings
     +- alrdwr_to_bram          system clock side of the RAM
     +- usb_fe_axis_rx          streams to IN endpoint rings
     +- usb_fe_axis_tx          OUT endpoint rings to streams
     +- axis_opt_cc_fifo x2     ring accounting messages between the clocks
```

| Module | Description | Verification |
|--------|-------------|--------------|
| `usb2_core` | USB function of the application: three IN and three OUT streams wired to the AL bridge, events, RX samples and TX samples. | TB |
| `usb2_ulpi_usbeps` | ULPI PHY to packet streams. Holds the endpoint table (ring offset, ring size, max packet). | Formal, TB |
| `usb2_phy_chirp` | ULPI link: PHY setup, bus reset, high-speed chirp, suspend, token and data CRC. | Formal, TB |
| `usb2_tran_if` | Bulk and control transactions on per-endpoint rings; standard requests answered in hardware. | Formal |
| `usb_fe_axis_rx` | IN endpoints: up to 15 streams into the rings. | Formal |
| `usb_fe_axis_tx` | OUT endpoints: rings to up to 15 streams. | Formal |
| `usb_rom_descriptors` | Descriptor ROM with a lookup by type and index; high-speed and full-speed pages. | |
| `usbeps_al_bridge` | AL accesses over endpoint 1. | |
| `usbeps_tx_deframer` | Parses the 16-byte TX burst header, writes the payload to the TX RAM, emits burst descriptors, drops late bursts. | |
| `al_ram_to_rx_usbeps` | RX mover for USB: RAM to 32-bit stream, with an optional status trailer. | |
| `usb_crc5_11_inv`, `usb_crc16_8_invr` | Token and data CRC. | |
| `usb_enums.vh` | PID and request codes. | |

Endpoints:

| Endpoint | Type | Content |
|----------|------|---------|
| 0 | Control | Enumeration in `usb2_tran_if` |
| 1 OUT / IN | Bulk, 512 | Register access (`usbeps_al_bridge`) |
| 2 IN | Interrupt, 64 | Event words |
| 3 IN | Bulk, 512 | RX samples |
| 3 OUT | Bulk, 512 | TX samples |

Register access protocol on endpoint 1: the first DW of a request is
`[31]` 1 = read, `[20:16]` length in DW minus one (up to 32 DW), low bits the
word address. A write is followed by its data DWs and has no response. A read
returns exactly the data DWs on endpoint 1 IN. Requests may follow each other
in one packet.

### Peripherals

| Module | Description |
|--------|-------------|
| `axis_i2c_sphy` | I2C bit level: start, stop, data, ack symbols; SCL = clk / (4 x `CLOCK_DIV`). |
| `axis_i2c_smaster` | I2C byte level: one write-then-read transaction on one of `BUS_COUNT` buses. |
| `axis_i2c_dme_wrapper` | One 32-bit command per transaction: up to 3 bytes written, up to 4 read, 4 device addresses from a lookup register on 2 buses. Kept for compatibility with existing host software. |
| `axis_rffe_smaster` | MIPI RFFE master: one command sequence (Register 0 Write, Register Write / Read, Extended Register Write / Read) on one of `BUS_COUNT` buses with a common SCLK; SCLK = clk / (2 x `CLOCK_DIV`). Request and response ports as `axis_i2c_smaster`. |
| `axis_rffe_wrapper` | `axis_rffe_smaster` behind the ports of `axis_i2c_dme_wrapper`. One 32-bit command per sequence: `[31:28]` bus, `[27:24]` slave address, `[23:16]` command, `[15:8]` and `[7:0]` the two frames after the command; up to 2 bytes read back. |
| `axis_tag_spi` | SPI master core: per-transfer length, divider, mode and chip select; multi-word transactions. |
| `axis_spi_wrapper` | One register: a write starts a fixed-size transfer, a read returns the last received word. |
| `axis_spi_ext_wrapper` | The same with a configuration register: `[7:0]` divider, `[8+]` chip select, `[15:14]` bytes minus one. |
| `al_spi_memory` | Flash command engine: opcode, optional address, dummy bits, and a data phase to or from a RAM over AL. |
| `al_spi_memory_wrapper` | Host register interface for `al_spi_memory`. Kept for compatibility with existing host software. |
| `simple_uart_tx`, `simple_uart_rx`, `uart_divider` | 8N1 UART. |
| `simple_uart_trx_axisfifo` | UART with TX and RX FIFOs behind one register. Reading pops the RX FIFO. |
| `axis_gpio` | Up to 15 pins: masked write, set, clear, per-pin mode (input, output, two alternate functions). |

### `misc/`, `lfsr/`, `xilinx/`

| Module | Description | Verification |
|--------|-------------|--------------|
| `ctz_clz` | Count trailing or leading zeros; the priority encoder of all arbiters. | Formal |
| `clock_measurement` | Counts cycles of a clock between reference pulses. | |
| `time_sync` | Starts the RX and TX sample timers on a selected condition (1PPS, streaming ready, both, free run). | |
| `lfsr_generator`, `lfsr_checker` | PRBS source and self-synchronizing checker with error counters. | |
| `dsp48e1_pipeline`, `dsp48e2_pipeline` | DSP48 with per-operation control and a 4-stage valid pipeline, for `reconf_dsp_elem`. | |
| `xilinx_pcie_mmcm` | 7-series PCIe clocking. The module is named `xilinx_pci_mmcm`. | |
| `xlnx_startup_mmcm` | Selects PCIe or USB start-up from the state of the PCIe clock and sequences the USB resets. | |

## 7. Verification

All verification is in [`sym/`](../sym), one directory per module. Tools are
listed in the [requirements](../README.md#requirements).

| Path | Contents |
|------|----------|
| `sym/<module>/run_iverilog.sh`, `tb_<module>.v` | Simulation testbench (Icarus Verilog). |
| `sym/<module>/formal/` | Formal harness. |
| `sym/<module>/formal/<module>.sby` | SymbiYosys tasks. The header comment lists the tasks and what each proves. |
| `sym/<module>/formal/fv_<module>.sv` | Harness: environment assumptions and properties. |
| `sym/<module>/formal/run_formal.sh` | Runs all tasks, or the ones named or matched on the command line. |
| `sym/lib/` | Shared simulation models (`ram_sxp_sym.v`, CORDIC model, RFFE slave `rffe_slave_sym.v`). |
| `sym/xilinx/` | Simulation models of the Xilinx primitives. |

```sh
sym/axis_fifo/run_iverilog.sh
sym/axis_fifo_trd/formal/run_formal.sh               # all tasks
sym/axis_fifo_trd/formal/run_formal.sh prove_w4      # one task
```

### Formal harnesses

Task names follow a pattern: `bmc_*` bounded check, `prove_*` / `kind_*` /
`ind_*` unbounded proof, `live_*` bounded liveness (no deadlock under a fair
environment), `cover_*` reachability. The suffix names the configuration
(bus width, channel count, parameter set). A few tasks are expected to fail
and document a known limitation; the `.sby` header says which.

| Library module | Harness |
|----------------|---------|
| `bus/alrdwr_to_bram` | `sym/alrdwr_to_bram/formal` |
| `cc/axis_cc_fifo` | `sym/axis_cc_fifo/formal` |
| `mem/axis_fifo` | `sym/axis_fifo/formal` |
| `mem/axis_fifo_pkt` | `sym/axis_fifo_pkt/formal` |
| `mem/axis_fifo_trd` | `sym/axis_fifo_trd/formal` |
| `mem/axis_expand` | `sym/axis_expand/formal` |
| `mem/axis_shrink` | `sym/axis_shrink/formal` |
| `misc/ctz_clz` | `sym/ctz_clz/formal` |
| `pci/axis_pcie_to_al_us` | `sym/axis_pcie_to_al_us/formal` |
| `pci/al_ram_to_pcie_memwr` | `sym/al_ram_to_pcie_memwr/formal` |
| `pci/pcie_notification_gen_us` | `sym/pcie_notification_gen_us/formal` |
| `dma/dma_rxrq_us` | `sym/dma_rxrq_us/formal` |
| `dma/dma_tx_wrapper` (with `circ_dma_tx_engine`, `dma_tx_pcie`) | `sym/dma_tx_wrapper/formal` |
| `fe/fe_ext_rx` | `sym/fe_ext_rx/formal` |
| `fe/fe_ext_tx2` (whole TX chain) | `sym/fe_ext_tx2/formal` |
| `fe/data_compacter` | `sym/data_compacter/formal` |
| `fe/data_expander` | `sym/data_expander/formal` |
| `fe/data_packer` | `sym/data_packer/formal` |
| `fe/data_unpacker2` | `sym/data_unpacker2/formal` |
| `dsp/reconf_dsp_fir` (address and feedback muxes) | `sym/reconf_dsp_fir/formal` |
| `rffe/axis_rffe_smaster` | `sym/axis_rffe_smaster/formal` |
| `usb/usb2_phy_chirp` | `sym/usb2_phy_chirp/formal` |
| `usb/usb2_tran_if` | `sym/usb2_tran_if/formal` |
| `usb/usb_fe_axis_rx` | `sym/usb_fe_axis_rx/formal` |
| `usb/usb_fe_axis_tx` | `sym/usb_fe_axis_tx/formal` |
| `usb/usb2_ulpi_usbeps` (system level) | `sym/usb2_ulpi_usbeps/formal` |

Harness conventions:

- The harness instantiates the unmodified RTL. Parameters are set per task
  with `chparam` in the `.sby` file.
- Dual-clock modules are proven with both sides on one clock. The crossing
  itself is covered by `sym/axis_cc_fifo`.
- Large memories are replaced by small or symbolic models
  (`ram_sxp_fv.v`, `fv_bram.v`, `fv_dsp48_stub.v`).
- Every stream output is checked for the stream rules of section 3 (valid
  held, payload stable). Data integrity is checked by tracking one symbolic
  beat or bit.

### Testbenches

| Library module | Testbench |
|----------------|-----------|
| `cc/axis_cc_fifo` | `sym/axis_cc_fifo` |
| `mem/axis_fifo`, `axis_fifo_pkt`, `axis_expand`, `axis_shrink`, `ram_sxp` | `sym/<module>` |
| `fe/data_compacter`, `data_expander`, `fe_ext_rx` | `sym/<module>` |
| `dsp/reconf_dsp_fir` | `sym/reconf_dsp_fir` |
| `rffe/axis_rffe_smaster`, `axis_rffe_wrapper` | `sym/<module>` (slave model `sym/lib/rffe_slave_sym.v`) |
| `usb/usb2_phy_chirp`, `usb2_core` | `sym/<module>` |
| `usb/usb2_ulpi_usbeps` | `sym/usb2_ulpi_usbeps/sim` |
| `dsp/iq_corr`, FIR and CORDIC inside the uSDR chains | `sym/usdr_iqimb`, `sym/usdr_rx_chain_ex`, `sym/usdr_tx_chain`, `sym/usdr_tx_chain_ex` |

### Adding a module

1. Write the file header: purpose, ports, formats, limitations.
2. Add `sym/<module>/tb_<module>.v` and `run_iverilog.sh`.
3. For control logic (FIFOs, bus adapters, state machines) add
   `sym/<module>/formal/` with the three files above. Copy the layout of a
   small harness such as `sym/axis_fifo_trd/formal`.
4. Add a line to the tables in sections 6 and 7 of this file.

## 8. Known issues

Open points found in the code. They do not affect the current boards unless
noted, but check them before you reuse a module in a new configuration.

| Module | Issue |
|--------|-------|
| `bus/alrd_mux` | With `SLAVE_COUNT = 1`, `m_al_araddr` and `m_al_arvalid` are assigned from each other's source. The application core uses 2 slaves. |
| `bus/event_serialzer` | `sn_event_ready` does not depend on the output stage being free, so an event raised while the output register is stalled is acknowledged and lost. |
| `bus/event_router` | The command field `[31:28]` and the status register described in its comment are not implemented. A bus number that is neither 15 nor below `DISP_COUNT` is not handled. |
| `bus/alwr_demux_axis` | No default for an address at or above `ADDR_TOTAL` when `ADDR_TOTAL` is not a power of two. |
| `cc/axis_cc_fifo` | `RX_VALID_PIPELINE_S = 1` breaks the stream rules: a single remaining word is not presented until another arrives. |
| `cc/axis_opt_cc_fifo` | The `DEEP = 0` crossing relies on the data settling within the synchronizer delay. |
| `mem/ram_sxp` | No initialization parameters. |
| `pci/pcie_rq_rc_al_mem` | Completion status is not parsed. |
| `usb/usb2_tran_if` | NYET is not sent; `SET_FEATURE(ENDPOINT_HALT)` and parts of `GET_STATUS` are missing. See the header. |
| `usb/usb_fe_axis_rx`, `usb_fe_axis_tx` | Stale ring messages after an endpoint reset; head-of-line blocking. See the headers. |
| `usb/usb2_ulpi_usbeps` | The endpoint table has high-speed sizes only. |
| `i2c/axis_i2c_smaster` | A transaction with no write bytes sends the address with the write bit. A transaction with no bytes at all is not handled. |
| `i2c/axis_i2c_dme_wrapper` | A NACK on a write-only command is not reported. |
| `rffe/axis_rffe_wrapper` | The error value of a two byte read cannot be told from data. Two unread results stop the command port until the first is read. |
| `uart/simple_uart_trx_axisfifo` | No overflow protection on the FIFOs; no interrupt. |
| `lfsr/lfsr_checker` | `MAX_ERROR` is unused; resynchronization starts after 16 consecutive bad words. |
| `dsp/reconf_dsp_elem` | The output shift is fixed at `WIDTH_B - 1` bits. |
| Files without the SPDX header | `dsp/dsp_dc_corr`, all of `dsp_fft/`, `lfsr/`, `uart/`, `mem/axis_expand`, `mem/axis_shrink`, `spi/axis_spi_ext_wrapper`, and in `usb/`: `usb2_core`, `usb2_ulpi_usbeps`, the two CRC modules, `usb_rom_descriptors`, `usbeps_al_bridge`, `usbeps_tx_deframer`. |
| Modules with no instance in `hw/` or `lib/` | `bus/axis_mux_simple`, `mem/axis_expand`, `mem/axis_shrink`, `fe/data_shuffle`, `fe/fe_ext_rx`, `dsp_fft/calc_pwr`, `dsp_fft/nco_mixer`. |
