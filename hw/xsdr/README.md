# sSDR, xSDR and XTRX FPGA build

This directory builds the FPGA images for the sSDR, xSDR and original XTRX
boards. It does not cover LimeSDR-XTRX. All boards share
`ssdrpro_common_top.v`, `app_xsdr.v`, the IP cores in `ip/`, and the project
script `xsdr_common.tcl`.

## Requirements

- Vivado 2025.1. Some IP cores in `ip/` were saved with 2025.1, and older
  versions cannot open them.
- `vivado` on `PATH`, for example:

  ```sh
  source /tools/Xilinx/2025.1/Vivado/settings64.sh
  ```

## Boards

| Board                       | Gen script    | Board script       | FPGA part            | Project directory   |
|-----------------------------|---------------|--------------------|----------------------|---------------------|
| sSDR rev2, sSDR rev2.5      | `ssdr_gen.sh` | `ssdr_r1.tcl`      | `xc7a35tcpg236-2`    | `ssdr_r1_top/`      |
| sSDR rev3                   | `ssdr_gen.sh` | `ssdr_r3.tcl`      | `xcau7p-fcva289-2-e` | `ssdr_r3_top/`      |
| xSDR                        | `xsdr_gen.sh` | `xsdr_r3.tcl`      | `xc7a50tcpg236-2`    | `xsdr_r3_top/`      |
| XTRX r4, CS edition         | `xtrx_gen.sh` | `xtrx_r45_35t.tcl` | `xc7a35tcpg236-2`    | `xtrx_r45_35t_top/` |
| XTRX r4 / r5, PRO edition   | `xtrx_gen.sh` | `xtrx_r45_50t.tcl` | `xc7a50tcpg236-2`    | `xtrx_r45_50t_top/` |

`xtrx_gen.sh` is for the original XTRX board, not LimeSDR-XTRX.

Each board script sets the FPGA part, project name, top module, board
constraints file, PCIe core, and implementation strategy, and then sources
`xsdr_common.tcl`.

| Board script       | Top module     | Constraints          | PCIe core              | Implementation strategy               |
|--------------------|----------------|----------------------|------------------------|---------------------------------------|
| `ssdr_r1.tcl`      | `ssdr_r0_top`  | `io_ssdr_r1_ucf.xdc` | `pcie_7x_0`            | `Performance_ExplorePostRoutePhysOpt` |
| `ssdr_r3.tcl`      | `ssdr_r2_top`  | `io_ssdr_r3_ucf.xdc` | `pcie4c_uscale_plus_0` | `Performance_RefinePlacement`         |
| `xsdr_r3.tcl`      | `xsdr_r3_top`  | `io_xsdr_r3_ucf.xdc` | `pcie_7x_0`            | `Performance_ExtraTimingOpt`          |
| `xtrx_r45_35t.tcl` | `xtrx_r45_top` | `io_xtrx_r45_ucf.xdc`| `pcie_7x_0`            | `Performance_Explore`                 |
| `xtrx_r45_50t.tcl` | `xtrx_r45_top` | `io_xtrx_r45_ucf.xdc`| `pcie_7x_0`            | `Performance_Explore`                 |

All boards also use `xsdr_impl.xdc`.

### Constraints of internal prototypes

`io_ssdr_r2_ucf.xdc` and `io_xsdr_r0_ucf.xdc` are constraints for internal
prototypes. No board of these revisions was sold, and no board script uses
these files. They are kept for history only.

- `io_ssdr_r2_ucf.xdc`: UltraScale+ sSDR prototype before sSDR rev3. It is
  not the sSDR rev2 board in the tables above, which uses
  `io_ssdr_r1_ucf.xdc`.
- `io_xsdr_r0_ucf.xdc`: xSDR prototype before the xSDR board of
  `io_xsdr_r3_ucf.xdc`.

## 1. Create the Vivado project

Run the scripts from this directory (`hw/xsdr`). They use relative paths.

To create the projects for a whole board family:

```sh
cd hw/xsdr
./ssdr_gen.sh    # sSDR rev2/rev2.5 and sSDR rev3
./xsdr_gen.sh    # xSDR
./xtrx_gen.sh    # XTRX CS (35t) and XTRX PRO (50t)
```

To create the project for one board, run its board script:

```sh
vivado -mode batch -nojournal -nolog -source ./ssdr_r3.tcl
```

The script creates the project, adds the sources from `lib/` and `hw/`,
imports and upgrades the IP cores, adds the constraints, sets the
implementation strategy, and turns on `.bin` generation. It does not run
synthesis or implementation.

The script fails if the project directory already exists. To recreate the
project, delete the directory first:

```sh
rm -rf ssdr_r3_top
```

## 2. Build the bitstream

### GUI

```sh
vivado ssdr_r3_top/ssdr_r3_top.xpr
```

Then click **Generate Bitstream**.

### Batch

```sh
cat > build.tcl <<'EOF'
open_project [lindex $argv 0]
launch_runs impl_1 -to_step write_bitstream -jobs 8
wait_on_run impl_1
EOF
vivado -mode batch -nojournal -nolog -source build.tcl -tclargs ssdr_r3_top/ssdr_r3_top.xpr
```

Replace `ssdr_r3_top/ssdr_r3_top.xpr` with the project for your board.

## Output

The build writes these files to `<project>/<project>.runs/impl_1/`:

- `<top module>.bit`: bitstream for JTAG programming
- `<top module>.bin`: image for the SPI flash

| Board                     | Output files                         |
|---------------------------|--------------------------------------|
| sSDR rev2, sSDR rev2.5    | `ssdr_r0_top.bit`, `ssdr_r0_top.bin` |
| sSDR rev3                 | `ssdr_r2_top.bit`, `ssdr_r2_top.bin` |
| xSDR                      | `xsdr_r3_top.bit`, `xsdr_r3_top.bin` |
| XTRX r4 CS, XTRX r4/r5 PRO | `xtrx_r45_top.bit`, `xtrx_r45_top.bin` |

## Device identification

All boards in this directory use the same USB VID/PID and, per FPGA family,
the same PCIe IDs. The host library tells the boards apart by the device ID
and revision in the FPGA hardware configuration register.

### USB

| Board     | VID      | PID      | Source                                         |
|-----------|----------|----------|------------------------------------------------|
| All boards | `0x3727` | `0x1011` | `USDR_PID` default in `app_xsdr.v`; VID in `lib/usb/usb_rom_descriptors.v` |

The host library maps `3727:1011` to the xSDR driver (`SDR_XSDR`). For
comparison, uSDR uses `3727:1001` (`hw/usdr`).

### PCIe

| Board                                       | PCIe core              | Vendor:Device | Subsystem   | Class code | Link        |
|---------------------------------------------|------------------------|---------------|-------------|------------|-------------|
| sSDR rev2/rev2.5, xSDR, XTRX CS, XTRX PRO   | `pcie_7x_0`            | `10EE:7049`   | `10EE:0007` | `0x058000` | Gen2 x2     |
| sSDR rev3                                   | `pcie4c_uscale_plus_0` | `10EE:9049`   | `10EE:0007` | `0x058000` | Gen3 x4     |

The IDs are set in the IP core configuration (`ip/<core>/<core>.xci`).
The `usdr_pcie_uram` kernel driver binds to both `10EE:7049` and `10EE:9049`.

### Device ID register

| Board                     | `DEVICE_ID` | `DEVICE_REVISION` | Host library name |
|---------------------------|-------------|-------------------|-------------------|
| sSDR rev2, sSDR rev2.5    | `0x31`      | `0x00`            | `SSDR_DEV`        |
| sSDR rev3                 | `0x33`      | `0x00`            | `SSDRPRO_DEV`     |
| xSDR                      | `0x30`      | `0x01`            | `XSDR_DEV`        |
| XTRX r4 CS, XTRX r4/r5 PRO | `0x2e`      | `0x01`            | `XTRX_DEV`        |

The values are parameters of each top module. The host library names are
from `src/lib/device/m2_lm7_1/xsdr_ctrl.h` in usdr-lib.

## Build options

A board script can set these variables before it sources `xsdr_common.tcl`:

- `xsdr_defines`: Verilog defines for the project. Every board script sets
  `FE_TX_IPCORE=fe_ext_tx2 DEBUG_PCIE=1`.
- `impl_strategy`: implementation strategy for `impl_1`.

Edit the board script before you create the project. To change the defines in
an existing project, use **Settings → General → Verilog options**.
