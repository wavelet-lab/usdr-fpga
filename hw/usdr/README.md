# uSDR FPGA build

## Requirements

- Vivado 2025.1. Some IP cores in `ip/` were saved with 2025.1, and older
  versions cannot open them.
- `vivado` on `PATH`, for example:

  ```sh
  source /tools/Xilinx/2025.1/Vivado/settings64.sh
  ```

## Board variants

| Script            | FPGA part          | Board     | Project directory |
|-------------------|--------------------|-----------|-------------------|
| `usdr_top_35t.sh` | `xc7a35tcpg236-2`  | uSDR      | `usdr_35t/`       |
| `usdr_top_50t.sh` | `xc7a50tcpg236-2`  | uSDR PRO  | `usdr_50t/`       |

Both scripts use the same sources, IP, and constraints (`usdr_ucf_r3.xdc`).
Only the FPGA part is different. Each wrapper (`usdr_top_35t.tcl`,
`usdr_top_50t.tcl`) sets the part, project name, and Verilog defines, and then
sources the shared `usdr_top.tcl`.

## 1. Create the Vivado project

Run the script for your board. You can run it from any directory:

```sh
./usdr_top_35t.sh    # uSDR
./usdr_top_50t.sh    # uSDR PRO
```

The script creates the project, adds the sources from `lib/` and `hw/`,
imports and upgrades the IP cores, adds the constraints, and turns on `.bin`
generation. It does not run synthesis or implementation.

The script fails if the project directory already exists. To recreate the
project, delete the directory first:

```sh
rm -rf usdr_35t    # or usdr_50t
```

## 2. Build the bitstream

### GUI

```sh
vivado usdr_35t/usdr_35t.xpr    # or usdr_50t/usdr_50t.xpr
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

For uSDR PRO, use `usdr_50t/usdr_50t.xpr` instead.

## Output

The top module is `usdr_top_all`. The build writes these files to
`<project>/<project>.runs/impl_1/`:

- `usdr_top_all.bit`: bitstream for JTAG programming
- `usdr_top_all.bin`: image for the SPI flash

The SPI flash is configured for x4 boot (see `usdr_ucf_r3.xdc`).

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
