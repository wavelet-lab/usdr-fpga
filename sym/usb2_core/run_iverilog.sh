#!/usr/bin/env bash
# usb2_core bulk IN (s_axis_usbtx -> EP 0x83) throughput testbench:
# PHY init, HS chirp, enumeration, then streaming with bus utilization stats.
#
#   ./run_iverilog.sh [options] [+plusargs...]
#
#   ./run_iverilog.sh                       # default run
#   ./run_iverilog.sh +uframes=80 +verbose  # plusargs go to the simulation
#   ./run_iverilog.sh --vcd                 # waveforms of the whole run
#   ./run_iverilog.sh --vcd=stream --fst    # waveforms from the start of streaming, FST
#   RTL_USB=/path/to/lib/usb ./run_iverilog.sh   # another lib/usb version
#
# Options (or the environment variables in brackets):
#   --vcd[=all|stream]  (VCD=1|all|stream)  dump waveforms to
#                       build/iverilog/tb_usb2_core.{vcd,fst}
#                       all: whole run (~13 ms simulated: ~10 MB as FST,
#                       several hundred MB as VCD)
#                       stream: from the start of streaming (skips PHY init,
#                       chirps and enumeration)
#   --fst               (FST=1)  FST instead of VCD: much smaller, GTKWave
#   --uframes=N         short for +uframes=N (measured microframes; fewer =
#                       shorter dump)
#
# See tb_usb2_core.sv for the plusargs.
set -uo pipefail

ROOT_DIR=$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)
TB_DIR="$ROOT_DIR/sym/usb2_core"
BUILD_DIR="$TB_DIR/build/iverilog"
mkdir -p "$BUILD_DIR"
RTL_USB=${RTL_USB:-$ROOT_DIR/lib/usb}

DUMP=${VCD:-}
[[ "$DUMP" == 1 ]] && DUMP=all
FMT=vcd
[[ -n "${FST:-}" && "${FST:-}" != 0 ]] && FMT=fst
PLUSARGS=()
for a in "$@"; do
  case "$a" in
  --vcd)       DUMP=all ;;
  --vcd=*)     DUMP=${a#--vcd=} ;;
  --fst)       FMT=fst ;;
  --uframes=*) PLUSARGS+=("+uframes=${a#--uframes=}") ;;
  -h|--help)   sed -n '2,/^set /p' "$0" | sed '$d; s/^# \{0,1\}//'; exit 0 ;;
  +*)          PLUSARGS+=("$a") ;;
  *)           echo "unknown option: $a (--help)"; exit 2 ;;
  esac
done
VVP_EXT=()
if [[ -n "$DUMP" ]]; then
  if [[ "$DUMP" != all && "$DUMP" != stream ]]; then
    echo "--vcd must be all or stream"; exit 2
  fi
  dumpfile="$BUILD_DIR/tb_usb2_core.$FMT"
  rm -f "$dumpfile"
  VVP_EXT+=("-$FMT")
  PLUSARGS+=("+dump=$DUMP" "+dumpfile=$dumpfile")
fi

# sim_models.v provides blk_mem_gen_usb, vio_usb and a behavioural ram_sxp:
# SYM is not defined, so the HS idle (T_WTREV) timer of usb2_phy_chirp is
# active and has to be kept alive by the SOFs of the host model.
out="$BUILD_DIR/tb_usb2_core.out"
if ! iverilog -g2012 -Wall -Wno-timescale -Wno-implicit-dimensions -Wno-portbind \
    -I "$RTL_USB" -I "$ROOT_DIR/hw" \
    -y "$RTL_USB" -y "$ROOT_DIR/lib/cc" -y "$ROOT_DIR/lib/mem" -y "$ROOT_DIR/lib/bus" -y "$ROOT_DIR/sym/xilinx" \
    -s tb_usb2_core -o "$out" \
    "$TB_DIR/sim_models.v" "$TB_DIR/ulpi_hs_phy.sv" "$TB_DIR/tb_usb2_core.sv" \
    > "$BUILD_DIR/build.log" 2>&1; then
  cat "$BUILD_DIR/build.log"; exit 1
fi
grep -v "^$" "$BUILD_DIR/build.log" | grep -iv "sorry\|timescale" | head -20

log="$BUILD_DIR/tb_usb2_core.log"
(cd "$BUILD_DIR" && vvp -n "$out" "${VVP_EXT[@]}" "${PLUSARGS[@]}") 2>&1 | tee "$log" | grep -v "PHY: reg\["
[[ -n "$DUMP" ]] && echo "waveforms: $dumpfile ($(du -h "$dumpfile" 2>/dev/null | cut -f1))"
grep -q "^PASS tb_usb2_core" "$log"
