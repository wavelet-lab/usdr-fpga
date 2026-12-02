#!/usr/bin/env bash
# usdr_rx_chain vs usdr_rx_chain_ex equivalence (Vivado xsim, unisims + cordic_1).
#   CORDIC=dpi ./run_sim.sh     # cordic_1: netlist (default) | dpi | model, see sym/lib/cordic_1_select.sh
#
#   ./run_sim.sh                   # default program set
#   ./run_sim.sh dec2_clkr2 bp     # selected programs (ucode/<name>.mem)
#   NOUT=1000 ./run_sim.sh
#   DLY=2 ./run_sim.sh             # skip the alignment pass (delay in clocks)
#
# Per program: pass 1 finds the input delay that makes both DUTs start on the same ADC
# pair, pass 2 runs with it and cmp_out.py compares the output words.
set -euo pipefail

VIVADO=${VIVADO:-/tools/Xilinx/Vivado/2023.2}
ROOT_DIR=$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)
TB_DIR="$ROOT_DIR/sym/usdr_rx_chain_ex"
BUILD_DIR="$TB_DIR/build"
NOUT=${NOUT:-400}
mkdir -p "$BUILD_DIR"
source "$VIVADO/settings64.sh" >/dev/null

SRCS=(
  "$ROOT_DIR/hw/usdr/usdr_rx_chain.v"
  "$ROOT_DIR/hw/usdr/usdr_rx_chain_ex.v"
  "$ROOT_DIR/lib/dsp/dsp_dc_corr.v"
  "$ROOT_DIR/lib/dsp/iq_corr.v"
  "$ROOT_DIR/lib/dsp/dc_estimator.v"
  "$ROOT_DIR/lib/dsp/reconf_dsp_fir.v"
  "$ROOT_DIR/lib/dsp/reconf_dsp_elem.v"
  "$ROOT_DIR/lib/mem/srl_ra.v"
  "$ROOT_DIR/lib/mem/axis_fifo_trd.v"
  "$ROOT_DIR/lib/mem/ram_sxp.v"
  "$ROOT_DIR/sym/lib/ram_sxp_sym.v"
  "$ROOT_DIR/lib/bus/axis_opt_pipeline.v"
  "$ROOT_DIR/lib/xilinx/dsp48e1_pipeline.v"
  "$ROOT_DIR/lib/xilinx/dsp48e2_pipeline.v"
  "$ROOT_DIR/lib/cc/axis_cc_fifo.v"
  "$ROOT_DIR/lib/cc/cc_counter.v"
  "$ROOT_DIR/lib/cc/synchronizer.v"
  "$TB_DIR/tb_usdr_rx_chain_ex.v"
  "$VIVADO/data/verilog/src/glbl.v"
)

cd "$BUILD_DIR"
source "$ROOT_DIR/sym/lib/cordic_1_select.sh"   # CORDIC=netlist|dpi|model
cordic_1_compile
if ! xvlog -d SYM "${SRCS[@]}" > xvlog.log 2>&1; then grep -E "ERROR|WARNING: \[VRFC 10-(3091|2938)" xvlog.log; echo "xvlog failed"; exit 1; fi
if ! xelab -debug off -L unisims_ver -L unimacro_ver -L secureip --timescale 1ns/1ps $CORDIC_XELAB \
     tb_usdr_rx_chain_ex glbl -s tb_snap > xelab.log 2>&1; then grep -E "ERROR" xelab.log; echo "xelab failed"; exit 1; fi

PROGS=("$@")
[ ${#PROGS[@]} -eq 0 ] && PROGS=(bp dec2_clkr2 dec4_clkr2_S dec8_clkr2 dec16_clkr2 dec32_clkr2)

rc=0
for p in "${PROGS[@]}"; do
  d="$BUILD_DIR/$p"; mkdir -p "$d"
  uc="$TB_DIR/ucode/$p.mem"
  # pass 1 (once): input delay that aligns the two DUTs; depends only on reset timing
  if [ -z "${DLY:-}" ]; then
    xsim tb_snap -R --testplusarg "ucode=$uc" --testplusarg "nout=4" --testplusarg "outdir=$d" \
         --testplusarg "dly_new=0" > "$d/pass1.log" 2>&1
    DLY=$(python3 "$TB_DIR/cmp_out.py" align "$d/align.txt")
    echo "  input delay for new DUT: $DLY clocks"
  fi
  dly=$DLY
  xsim tb_snap -R --testplusarg "ucode=$uc" --testplusarg "nout=$NOUT" --testplusarg "outdir=$d" \
       --testplusarg "dly_new=$dly" > "$d/pass2.log" 2>&1
  grep -E "DONE|TIMEOUT|reconf_dsp_fir:" "$d/pass2.log" | head -3 | sed "s/^/  [$p] /"
  python3 "$TB_DIR/cmp_out.py" align "$d/align.txt" | grep -qx 0 || { echo "  [$p] input alignment check FAILED"; rc=1; }
  if ! python3 "$TB_DIR/cmp_out.py" cmp "$d/out_old.txt" "$d/out_new.txt" "$p dly_new=$dly"; then rc=1; fi
done
exit $rc
