#!/usr/bin/env bash
# IQ imbalance correction test of usdr_rx_chain / usdr_rx_chain_ex / usdr_tx_chain /
# usdr_tx_chain_ex with host-computed CFG_REG_IQIMB_* values (see iqimb_check.py).
#
#   ./run_iqimb.sh                 # cordic_1 from the Xilinx C model (CORDIC=dpi, default here)
#   CORDIC=netlist ./run_iqimb.sh  # IP simulation netlist;  CORDIC=model: pure Verilog model
set -euo pipefail
VIVADO=${VIVADO:-/tools/Xilinx/Vivado/2023.2}
ROOT_DIR=$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)
TB_DIR="$ROOT_DIR/sym/usdr_iqimb"
BUILD_DIR="$TB_DIR/build"
CORDIC=${CORDIC:-dpi}
mkdir -p "$BUILD_DIR"
source "$VIVADO/settings64.sh" >/dev/null

SRCS=(
  "$ROOT_DIR/hw/usdr/usdr_rx_chain.v"
  "$ROOT_DIR/hw/usdr/usdr_rx_chain_ex.v"
  "$ROOT_DIR/hw/usdr/usdr_tx_chain_ex.v"
  "$ROOT_DIR/lib/dsp/dsp_dc_corr.v"
  "$ROOT_DIR/lib/dsp/dc_estimator.v"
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
  "$TB_DIR/tb_usdr_iqimb.v"
  "$VIVADO/data/verilog/src/glbl.v"
)

cd "$BUILD_DIR"
source "$ROOT_DIR/sym/lib/cordic_1_select.sh"
cordic_1_compile
# usdr_tx_chain has `ifdef SYM shortcuts in its output path: build it without SYM
xvlog "$ROOT_DIR/hw/usdr/usdr_tx_chain.v" > xvlog_old.log 2>&1 || { grep ERROR xvlog_old.log; exit 1; }
xvlog -d SYM "${SRCS[@]}" > xvlog.log 2>&1 || { grep ERROR xvlog.log; echo "xvlog failed"; exit 1; }
xelab -debug off -L unisims_ver -L unimacro_ver -L secureip --timescale 1ns/1ps $CORDIC_XELAB \
      tb_usdr_iqimb glbl -s tb_iq > xelab.log 2>&1 || { grep ERROR xelab.log; echo "xelab failed"; exit 1; }
python3 "$TB_DIR/iqimb_check.py" tb_iq "$ROOT_DIR/sym/usdr_rx_chain_ex/ucode/bp.mem" "$BUILD_DIR"
