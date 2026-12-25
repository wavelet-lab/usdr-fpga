# usdr-fpga

FPGA gateware for the Wavelet Lab SDR boards: uSDR, sSDR, xSDR and the
original XTRX. Each board connects an RF transceiver to a host over PCIe or
USB 2.0 and streams timestamped IQ samples in both directions.

The host side (kernel driver and user-space library) is
[usdr-lib](https://github.com/wavelet-lab/usdr-lib).

## Supported devices

| Board                      | FPGA                 | RF chip  | Host link             | Sources    | Build instructions                     |
|----------------------------|----------------------|----------|-----------------------|------------|----------------------------------------|
| uSDR rev2                  | `xc7a35tcpg236-2`    | LMS6002D | PCIe Gen2 x2, USB 2.0 | `hw/usdr/` | [hw/usdr/README.md](hw/usdr/README.md) |
| uSDR (rev3, rev4)          | `xc7a35tcpg236-2`    | LMS6002D | PCIe Gen2 x2, USB 2.0 | `hw/usdr/` | [hw/usdr/README.md](hw/usdr/README.md) |
| uSDR PRO (rev3, rev4)      | `xc7a50tcpg236-2`    | LMS6002D | PCIe Gen2 x2, USB 2.0 | `hw/usdr/` | [hw/usdr/README.md](hw/usdr/README.md) |
| sSDR rev2, sSDR rev2.5     | `xc7a35tcpg236-2`    | LMS7002M | PCIe Gen2 x2, USB 2.0 | `hw/xsdr/` | [hw/xsdr/README.md](hw/xsdr/README.md) |
| sSDR rev3                  | `xcau7p-fcva289-2-e` | LMS7002M | PCIe Gen3 x4, USB 2.0 | `hw/xsdr/` | [hw/xsdr/README.md](hw/xsdr/README.md) |
| xSDR                       | `xc7a50tcpg236-2`    | LMS7002M | PCIe Gen2 x2, USB 2.0 | `hw/xsdr/` | [hw/xsdr/README.md](hw/xsdr/README.md) |
| XTRX r4, CS edition        | `xc7a35tcpg236-2`    | LMS7002M | PCIe Gen2 x2, USB 2.0 | `hw/xsdr/` | [hw/xsdr/README.md](hw/xsdr/README.md) |
| XTRX r4 / r5, PRO edition  | `xc7a50tcpg236-2`    | LMS7002M | PCIe Gen2 x2, USB 2.0 | `hw/xsdr/` | [hw/xsdr/README.md](hw/xsdr/README.md) |

The uSDR and uSDR PRO boards were made as rev3 and rev4; one build covers both
revisions. uSDR rev2 is an earlier board with its own build. USB startup mode
does not work on rev2 because of a USB clock routing bug on the board.

XTRX here means the original XTRX board, not LimeSDR-XTRX.

The host tells the boards apart by these IDs:

| Board                  | USB VID:PID | PCIe Vendor:Device | `DEVICE_ID` register |
|------------------------|-------------|--------------------|----------------------|
| uSDR rev2, uSDR, uSDR PRO | `3727:1001` | `10EE:7044`        | `0x2f`               |
| sSDR rev2, sSDR rev2.5 | `3727:1011` | `10EE:7049`        | `0x31`               |
| sSDR rev3              | `3727:1011` | `10EE:9049`        | `0x33`               |
| xSDR                   | `3727:1011` | `10EE:7049`        | `0x30`               |
| XTRX CS, XTRX PRO      | `3727:1011` | `10EE:7049`        | `0x2e`               |

## Requirements

| Task                  | Tools                                                             |
|-----------------------|-------------------------------------------------------------------|
| Build a bitstream     | Vivado 2025.1. Older versions cannot open some of the IP cores.   |
| Run the testbenches   | Icarus Verilog. A few testbenches need the Vivado simulator (xsim). |
| Run the formal proofs | OSS CAD Suite: SymbiYosys (`sby`), Yosys, `yosys-abc`, Yices, rIC3. |
| Program and debug     | Vivado hardware manager and a JTAG cable.                         |
| Simulate a board for the host library | Verilator 5 (tested with 5.020), CMake 3.16, a C++17 compiler, and a clone of usdr-lib. |

## Repository layout

| Path     | Contents |
|----------|----------|
| `hw/`    | Board designs: top modules, constraints, IP core configurations, and project scripts. |
| `lib/`   | Board-independent RTL, shared by all boards. See [lib/README.md](lib/README.md). |
| `sym/`   | Testbenches and formal harnesses, one directory per module. |
| `debug/` | Board-independent debug tools. See [debug/README.md](debug/README.md). |
| `scripts/` | Scripts that create the Vivado projects and build the bitstreams of all boards. |
| `tools/` | Host-side tools: generators of data for the RTL, and the simulation of a whole board for the host software. See [`tools/`](#tools-host-side-tools). |

### `hw/`: board designs

| Path                              | Contents |
|-----------------------------------|----------|
| `hw/usdr/`                        | uSDR rev2, uSDR and uSDR PRO. |
| `hw/xsdr/`                        | sSDR, xSDR and XTRX. They share one top-level core and one project script. |
| `hw/<family>/ip/`                 | Vivado IP core configurations (`.xci`): PCIe, block RAM, FFT, CORDIC, VIO. |
| `hw/usdr_app_generic_us.v`        | Application core used by every board: control plane, DMA, sample buffers, peripherals. |
| `hw/usdr_app_generic_const.vh`    | Register numbers of the application core. |
| `hw/csr.vh`, `hw/axi_helpers.vh`  | Macros that declare register ports and stream ports. |

### `lib/`: shared RTL

[lib/README.md](lib/README.md) describes the library: its conventions, the AL
bus, every module, which module to use for a given job, and where the
testbenches and formal proofs are.

| Path           | Contents |
|----------------|----------|
| `lib/bus/`     | AL register bus muxes and demuxes, stream muxes and pipeline stages, event routing. |
| `lib/cc/`      | Clock-domain crossing: synchronizer, dual-clock stream FIFO, counter crossing. |
| `lib/dma/`     | RX and TX DMA engines. See [dma_rxrq_us.md](lib/dma/dma_rxrq_us.md) and [dma_tx_wrapper.md](lib/dma/dma_tx_wrapper.md). |
| `lib/dsp/`     | DC and IQ correction, reconfigurable FIR engine, RX DSP chain. |
| `lib/dsp_fft/` | FFT with log-power output, NCO mixer. |
| `lib/fe/`      | RX and TX front ends: timed bursts, sample packing, channel mapping. |
| `lib/mem/`     | Stream FIFOs, width converters, RAM wrappers. |
| `lib/pci/`     | PCIe request and completion handling, interrupts, tag allocation. |
| `lib/usb/`     | USB 2.0 device core for a ULPI PHY, endpoints, descriptors. |
| `lib/i2c/`, `lib/spi/`, `lib/uart/`, `lib/gpio/` | Low-speed peripherals. |
| `lib/lfsr/`, `lib/misc/` | LFSR generator and checker, clock measurement, time sync, bit counting. |
| `lib/xilinx/`  | Xilinx-specific blocks: MMCM wrappers, DSP48 pipelines. |

### `sym/`: verification

| Path                    | Contents |
|-------------------------|----------|
| `sym/<module>/`         | Testbench for `<module>` and a script that runs it (`run_iverilog.sh`). |
| `sym/<module>/formal/`  | SymbiYosys harness and `run_formal.sh`. |
| `sym/lib/`              | Simulation models shared by the testbenches. |
| `sym/xilinx/`           | Simulation models of the Xilinx primitives the RTL uses. |

Run a testbench or a proof with its script:

```sh
sym/axis_fifo/run_iverilog.sh
sym/axis_fifo/formal/run_formal.sh
```

Most scripts take a regular expression that selects configurations or tasks.
The header of each script lists its options.

### `scripts/`: build automation

| Path                          | Contents |
|-------------------------------|----------|
| `scripts/boards.sh`           | List of the known boards and their project scripts, and helpers shared by the scripts below. |
| `scripts/create_projects.sh`  | Creates the Vivado projects of all boards, or of the boards you select. |
| `scripts/build_all.sh`        | Builds the bitstreams of all boards, or of the boards you select, and reports timing. |
| `scripts/build_project.tcl`   | Builds one project. `build_all.sh` calls it. |
| `scripts/write_images.tcl`    | Writes the gold and master flash images of one board from its routed design. `build_all.sh -m` calls it. |

Run the scripts from any directory. Both scripts take regular expressions that
select boards by name. `-l` lists the names and `-h` shows the options.

```sh
scripts/create_projects.sh                 # create every project that does not exist yet
scripts/create_projects.sh -f 'usdr_.*'    # recreate the uSDR projects
scripts/build_all.sh -p 4                  # build all boards, four at a time
scripts/build_all.sh xsdr_r3 'xtrx.*'      # build xSDR and both XTRX boards
scripts/build_all.sh -m -p 4               # build all boards and write their gold and master flash images
scripts/build_all.sh -M -p 4               # write the flash images of the boards already built, without building
```

`build_all.sh` creates any missing project, runs synthesis and implementation
to the bitstream, and copies `<board>.bit`, `<board>.bin` and the routed
timing summary to `out/<board>/`. It writes a table with the status, WNS, WHS
and pulse-width slack of each board to `out/summary.txt`. Git ignores `out/`
and the project directories.

With `-m`, `build_all.sh` also writes the two multiboot flash images of each
board to `out/images/`: `<board>_<fpga>_gold.bin`, the fallback image at flash
address 0, and `<board>_<fpga>_master.bin`, the operational image the gold
image jumps to. An example is `usdr_r3_35T_gold.bin`. `boards.sh` sets the
board name and FPGA type of each image. The settings that differ between the
two images are in the `*_boot_gold.xdc` and `*_boot_master.xdc` files in
`hw/usdr/` and `hw/xsdr/`. The script applies them to the routed design and
runs only `write_bitstream`, so it does not synthesize or implement the design
a second time, and both images hold the same logic. `-M` writes the images of
projects that are already built and builds nothing.

Each project also includes one of the two files, so a bitstream written from
the Vivado GUI is a gold image, or a master image for `usdr_r2`. A project
created before these files existed has no multiboot settings: recreate it with
`create_projects.sh -f`.

### `tools/`: host-side tools

| Path          | Contents |
|---------------|----------|
| `tools/firc/` | FIR compiler. It turns a chain of decimating or interpolating FIR filters into the microcode of the `reconf_dsp_fir` engine. See [tools/firc/doc/firc.md](tools/firc/doc/firc.md). |
| `tools/verilator/` | Simulation daemons `vsim_usdr` and `vsim_xsdr`: the application core of a board in Verilator, with models of the chips around it, as a device for the host library. See [tools/verilator/README.md](tools/verilator/README.md). |

The tools run on the host, not in the FPGA. The FIR compiler is a set of
Python 3 scripts. For example, list the filters it knows and compile one
chain:

```sh
tools/firc/firc.py --list
tools/firc/firc.py -c i128x -o prog.bin
```

The engine that runs the microcode is described in
[lib/dsp/reconf_dsp_fir.md](lib/dsp/reconf_dsp_fir.md).

The simulation daemons let host software run against the gateware without
hardware. A daemon simulates `app_usdr_pcie` or `app_xsdr` with the
parameters of the real top level and is reached in one of two ways:

- **PCIe**: through the `verilator` transport of usdr-lib, with a trace of
  the TLPs.
- **USB** (`--usb`): through models of the ULPI PHY and a USB host, exported
  over USB/IP. The device is attached system wide with the kernel's
  `vhci-hcd`, or to a single program with a preloaded libusb stand-in. The
  host can be limited to full speed and can inject lost tokens and broken
  CRCs.

```sh
cmake -S tools/verilator -B build-vsim -DUSDR_LIB_DIR=/path/to/usdr-lib
cmake --build build-vsim -j
build-vsim/vsim_usdr &                  # then, in the same directory:
usdr_dm_create -D bus=verilator -r 4e6 -b 0 -c 8 -f rx.dat
```

## Architecture

Every board wraps the same application core, `usdr_app_generic_us`:

```text
            +-- PCIe hard block --+
 host <---->|                     |<--> AL bus --> registers, I2C, SPI, UART, GPIO, flash
            +-- USB 2.0 (ULPI) ---+
                      |
                      +--> RX DMA <-- RX sample RAM <-- RX front end <-- ADC / RF chip
                      +--> TX DMA --> TX sample RAM --> TX front end --> DAC / RF chip
```

- The control plane is a 32-bit register bus (the AL bus). The PCIe and USB
  links both drive it.
- The RX front end writes timestamped bursts into a dual-clock RAM. The RX
  DMA engine moves them to host memory.
- The TX DMA engine reads host buffers into a second RAM. The TX front end
  plays each burst at its timestamp.
- The board top module (`hw/<family>/*_top.v`) adds the pins, clocks, the
  PCIe core, and the RF chip interface.

## Design guidelines

Follow these rules when you add or change RTL:

- **Language.** Write synthesizable RTL in Verilog-2001 (`.v`, `.vh`). Use
  SystemVerilog only for testbenches and formal harnesses in `sym/`.
- **Placement.** Put board-independent logic in `lib/`. Put pins, clocking,
  and IP instances in `hw/<family>/`.
- **Vendor primitives.** Keep Xilinx primitives in `lib/xilinx/` and in the
  board tops. The only exceptions are the memory wrappers `lib/mem/ram_sxp.v`
  and `lib/mem/srl_ra.v`. If you use a new primitive, add its simulation
  model to `sym/xilinx/`.
- **Interfaces.** Use valid/ready handshakes with AXI-Stream rules for every
  data path, including the AL bus channels. Declare stream wires with the
  macros in `hw/axi_helpers.vh` and registers with the macros in `hw/csr.vh`.
- **Reset.** Use a synchronous, active-high reset named `rst`.
- **Clock-domain crossing.** Cross domains only through the modules in
  `lib/cc/`. Do not write ad-hoc synchronizers.
- **File header.** Start each source file with the SPDX line
  `// SPDX-License-Identifier: CERN-OHL-P` and the copyright line. Then
  describe the module's ports and behaviour in a comment.
- **Verification.** Add a testbench in `sym/<module>/` for each new library
  module, and a formal harness in `sym/<module>/formal/` for control logic
  such as FIFOs, bus adapters, and state machines.
- **Projects.** Create Vivado projects with the scripts in `hw/<family>/`.
  Do not commit the generated project directories. Store IP cores as `.xci`
  files only.
- **Constraints.** Keep constraints that are common to a board family in one
  file (for example `hw/xsdr/xsdr_impl.xdc`) and the pin assignments in a file
  for each board.
- **Timing.** A build must meet setup and hold timing. If a board needs a
  non-default implementation strategy, set it in the board script.

## Where to find more

| Topic                                   | Document |
|-----------------------------------------|----------|
| Build uSDR rev2, uSDR and uSDR PRO      | [hw/usdr/README.md](hw/usdr/README.md) |
| Build sSDR, xSDR and XTRX; device IDs   | [hw/xsdr/README.md](hw/xsdr/README.md) |
| Library rules, AL bus, module reference | [lib/README.md](lib/README.md) |
| RX DMA engine                           | [lib/dma/dma_rxrq_us.md](lib/dma/dma_rxrq_us.md) |
| TX DMA chain                            | [lib/dma/dma_tx_wrapper.md](lib/dma/dma_tx_wrapper.md) |
| Application core `usdr_app_generic_us`   | [hw/usdr_app_generic_us.md](hw/usdr_app_generic_us.md) |
| FIR compiler (`tools/firc/`)            | [tools/firc/doc/firc.md](tools/firc/doc/firc.md) |
| Reconfigurable FIR engine               | [lib/dsp/reconf_dsp_fir.md](lib/dsp/reconf_dsp_fir.md) |
| Board simulation for the host library (`tools/verilator/`) | [tools/verilator/README.md](tools/verilator/README.md) |
| Simulated USB: PHY, host scheduler, USB/IP, attaching | [tools/verilator/usb/usb.md](tools/verilator/usb/usb.md) |
| TX front end formal proof               | [sym/fe_ext_tx2/formal/README.md](sym/fe_ext_tx2/formal/README.md) |
| PCIe link diagnostics over JTAG         | [debug/README.md](debug/README.md) |

## License

CERN Open Hardware Licence Version 2 - Permissive (CERN-OHL-P). See
[LICENSE](LICENSE).
