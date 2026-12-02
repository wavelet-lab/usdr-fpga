#!/usr/bin/env bash
# usdr_tx_chain vs usdr_tx_chain_ex equivalence (Vivado xsim, unisims + cordic_1).
#   CORDIC=dpi ./run_tx_sim.sh     # cordic_1: netlist (default) | dpi | model, see sym/lib/cordic_1_select.sh
#
#   ./run_tx_sim.sh                     # default program set
#   ./run_tx_sim.sh int2_clkr2_S bp     # selected programs (../usdr_rx_chain_ex/ucode/<name>.mem)
#   NOUT=1000 ./run_tx_sim.sh
#   DLY="0 3" ./run_tx_sim.sh           # skip the alignment pass ("dly_old dly_new", i_clk cycles)
set -euo pipefail

VIVADO=${VIVADO:-/tools/Xilinx/Vivado/2023.2}
ROOT_DIR=$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)
TB_DIR="$ROOT_DIR/sym/usdr_tx_chain_ex"
UC_DIR="$ROOT_DIR/sym/usdr_rx_chain_ex/ucode"
BUILD_DIR="$TB_DIR/build"
NOUT=${NOUT:-400}
mkdir -p "$BUILD_DIR"
source "$VIVADO/settings64.sh" >/dev/null

SRCS=(
  "$ROOT_DIR/hw/usdr/usdr_tx_chain_ex.v"
  "$ROOT_DIR/lib/dsp/iq_corr.v"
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
  "$TB_DIR/tb_usdr_tx_chain_ex.v"
  "$VIVADO/data/verilog/src/glbl.v"
)

cd "$BUILD_DIR"
source "$ROOT_DIR/sym/lib/cordic_1_select.sh"   # CORDIC=netlist|dpi|model
cordic_1_compile
# usdr_tx_chain has `ifdef SYM shortcuts in its output path: build it without SYM
if ! xvlog "$ROOT_DIR/hw/usdr/usdr_tx_chain.v" > xvlog_old.log 2>&1; then grep ERROR xvlog_old.log; exit 1; fi
if ! xvlog -d SYM "${SRCS[@]}" > xvlog.log 2>&1; then grep ERROR xvlog.log; echo "xvlog failed"; exit 1; fi
if ! xelab -debug off -L unisims_ver -L unimacro_ver -L secureip --timescale 1ns/1ps $CORDIC_XELAB \
     tb_usdr_tx_chain_ex glbl -s tb_tx > xelab.log 2>&1; then grep -E "ERROR" xelab.log; echo "xelab failed"; exit 1; fi

PROGS=("$@")
[ ${#PROGS[@]} -eq 0 ] && PROGS=(bp int2_clkr2_S int4_clkr2_S int8_clkr2 int16_clkr2 int32_clkr2)

rc=0
for p in "${PROGS[@]}"; do
  d="$BUILD_DIR/$p"; mkdir -p "$d"
  uc="$UC_DIR/$p.mem"
  if [ -z "${DLY:-}" ] || [ -n "${DLY_EACH:-}" ]; then
    xsim tb_tx -R --testplusarg "ucode=$uc" --testplusarg "nout=$NOUT" --testplusarg "outdir=$d" > "$d/pass1.log" 2>&1
    DLY=$(python3 "$TB_DIR/nco_align.py" "$d")
    echo "  source delays (old new): $DLY"
  fi
  read -r dold dnew <<<"$DLY"
  xsim tb_tx -R --testplusarg "ucode=$uc" --testplusarg "nout=$NOUT" --testplusarg "outdir=$d" \
       --testplusarg "dly_old=$dold" --testplusarg "dly_new=$dnew" > "$d/pass2.log" 2>&1
  grep -E "DONE|TIMEOUT|duty|reconf_dsp_fir:" "$d/pass2.log" | head -4 | sed "s/^/  [$p] /"
  python3 "$TB_DIR/nco_align.py" "$d" check | sed "s/^/  [$p] /" || { echo "  [$p] NCO alignment FAILED"; rc=1; }
  if ! python3 "$ROOT_DIR/sym/usdr_rx_chain_ex/cmp_out.py" cmp "$d/out_old.txt" "$d/out_new.txt" "$p"; then rc=1; fi
done
exit $rc
