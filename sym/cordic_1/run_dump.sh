#!/usr/bin/env bash
# Dump cordic_1 responses to random vectors (tb_cordic_1_dump.v) and compare models.
#
#   ./run_dump.sh            # IP netlist (reference) + both sym/lib/cordic_1_sym.v variants, compare
#   N=100000 SEED=5 ./run_dump.sh
#   ONLY=model|dpi|netlist ./run_dump.sh
#
# The netlist comes from the generated IP (hw/usdr/usdr/usdr.gen/.../cordic_1_sim_netlist.v,
# override with CORDIC_NETLIST). The DPI variant links the Xilinx bit-accurate C model.
set -euo pipefail
VIVADO=${VIVADO:-/tools/Xilinx/Vivado/2023.2}
ROOT_DIR=$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)
TB_DIR="$ROOT_DIR/sym/cordic_1"
NETLIST=${CORDIC_NETLIST:-$ROOT_DIR/hw/usdr/usdr/usdr.gen/sources_1/ip/cordic_1/cordic_1_sim_netlist.v}
source "$VIVADO/settings64.sh" >/dev/null
source "$ROOT_DIR/sym/lib/cordic_1_dpi.sh"

run() {  # name, xvlog args..., xelab extra
  local name=$1; shift
  local B="$TB_DIR/build/$name"; mkdir -p "$B"; cd "$B"
  xvlog "$@" "$TB_DIR/tb_cordic_1_dump.v" "$VIVADO/data/verilog/src/glbl.v" > xvlog.log 2>&1 || { grep ERROR xvlog.log; exit 1; }
  xelab -debug off -L unisims_ver -L secureip --timescale 1ns/1ps ${XELAB_EXTRA:-} tb_cordic_1_dump glbl -s snap > xelab.log 2>&1 || { grep ERROR xelab.log; exit 1; }
  xsim snap -R --testplusarg "n=${N:-20000}" --testplusarg "seed=${SEED:-1}" > xsim.log 2>&1
  echo "$name: $(grep first_ xsim.log)"
}

case "${ONLY:-all}" in all|netlist) [ -f "$NETLIST" ] && run netlist "$NETLIST" || echo "no netlist, skipped";; esac
case "${ONLY:-all}" in all|model) run model "$ROOT_DIR/sym/lib/cordic_1_sym.v";; esac
case "${ONLY:-all}" in all|dpi)
  cordic_1_dpi_build "$TB_DIR/build/dpi"
  XELAB_EXTRA="$CORDIC_1_DPI_XELAB" run dpi -sv -d CORDIC_1_DPI "$ROOT_DIR/sym/lib/cordic_1_sym.v";;
esac
if [ -f "$TB_DIR/build/netlist/out.txt" ]; then
  for m in model dpi; do
    [ -f "$TB_DIR/build/$m/out.txt" ] && python3 "$TB_DIR/cmp_dump.py" "$TB_DIR/build/netlist/out.txt" "$TB_DIR/build/$m/out.txt" "$m"
  done
fi
