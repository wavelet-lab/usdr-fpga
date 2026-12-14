# uSDR FPGA build

## Requirements

- Vivado 2025.1. Some IP cores in `ip/` were saved with 2025.1, and older
  versions cannot open them.
- `vivado` on `PATH`, for example:

  ```sh
  source /tools/Xilinx/2025.1/Vivado/settings64.sh
  ```

## Board variants

| Script            | FPGA part          | Board                | Project directory |
|-------------------|--------------------|----------------------|-------------------|
| `usdr_top_35t.sh` | `xc7a35tcpg236-2`  | uSDR (rev3/rev4)     | `usdr_35t/`       |
| `usdr_top_50t.sh` | `xc7a50tcpg236-2`  | uSDR PRO (rev3/rev4) | `usdr_50t/`       |
| `usdr_top_r2.sh`  | `xc7a35tcpg236-2`  | uSDR rev2            | `usdr_r2/`        |

All scripts use the same sources and IP, apart from the FFT core (see below).
The 35t and 50t builds use the `usdr_ucf_r3.xdc` pinout, which covers both rev3
and rev4 boards; the rev2 build uses `usdr_ucf_r2.xdc`. These files hold only
the board pinout and bitstream/flash settings. Clocks and timing exceptions are
shared in `usdr_impl.xdc`, which `usdr_top.tcl` adds after the board file. Each
wrapper (`usdr_top_35t.tcl`, `usdr_top_50t.tcl`, `usdr_top_r2.tcl`) sets the
part, project name, Verilog defines, constraints file, and FFT core, and then
sources the shared `usdr_top.tcl`.

The xc7a35t builds (35t and rev2) use `ip/xfft_0_no_ramb/xfft_0.xci`. This is
the same `xfft_0` core configured with no block RAM, so the design fits in the
35t's block RAM. The 50t build uses the stock `ip/xfft_0/xfft_0.xci`.

With the FFT in LUTs, the xc7a35t is about 90% full. The 35t and rev2 wrappers
set `usdr_impl_strategy` to `Congestion_SpreadLogic_high`, which meets setup
and hold timing there; the default strategy fails hold. The 50t wrapper sets
`Performance_ExplorePostRoutePhysOpt`: the design meets setup timing there only
after the post-route `phys_opt_design` step of this strategy.

### Telling rev2 from rev3/rev4

A rev2 board has a **green** soldermask. Rev3 and rev4 boards have a **blue**
soldermask.

> **uSDR rev2 limitation:** rev2 has a USB clock routing bug, so USB startup
> mode does not work on this board.

## 1. Create the Vivado project

Run the script for your board. You can run it from any directory:

```sh
./usdr_top_35t.sh    # uSDR (rev3/rev4)
./usdr_top_50t.sh    # uSDR PRO (rev3/rev4)
./usdr_top_r2.sh     # uSDR rev2
```

The script creates the project, adds the sources from `lib/` and `hw/`,
imports and upgrades the IP cores, adds the constraints, and turns on `.bin`
generation. It does not run synthesis or implementation.

The script fails if the project directory already exists. To recreate the
project, delete the directory first:

```sh
rm -rf usdr_35t    # or usdr_50t, usdr_r2
```

## 2. Build the bitstream

### GUI

```sh
vivado usdr_35t/usdr_35t.xpr    # or usdr_50t/usdr_50t.xpr, usdr_r2/usdr_r2.xpr
```

Then click **Generate Bitstream**.

### Batch

```sh
cat > build.tcl <<'EOF'
open_project usdr_35t/usdr_35t.xpr
launch_runs impl_1 -to_step write_bitstream -jobs 8
wait_on_run impl_1
EOF
vivado -mode batch -nojournal -nolog -source build.tcl
```

For uSDR PRO, use `usdr_50t/usdr_50t.xpr` instead. For uSDR rev2, use
`usdr_r2/usdr_r2.xpr`.

## Output

The top module is `usdr_top_all`. The build writes these files to
`<project>/<project>.runs/impl_1/`:

- `usdr_top_all.bit`: bitstream for JTAG programming
- `usdr_top_all.bin`: image for the SPI flash

The SPI flash is configured for x4 boot on rev3/rev4 (see `usdr_ucf_r3.xdc`)
and x1 boot on rev2 (see `usdr_ucf_r2.xdc`).

## Build options

The wrapper scripts set the Verilog defines in `usdr_defines`. The default is:

```tcl
set usdr_defines { FE_TX_IPCORE=fe_ext_tx2 DEBUG_PCIE=1 }
```

You can add these optional defines:

- `DEBUG_USDR_RX_CHAIN`: adds an ILA to the RX chain.
- `DEBUG_USDR_TX_CHAIN`: adds an ILA to the TX chain.

Edit the wrapper script before you create the project, or change the defines
later under **Settings → General → Verilog options**.
