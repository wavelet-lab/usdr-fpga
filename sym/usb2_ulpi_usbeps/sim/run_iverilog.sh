#!/usr/bin/env bash
# SPDX-License-Identifier: CERN-OHL-P
#
# Copyright 2026 Wavelet Lab
#
# USDR PROJECT
#
# usb2_ulpi_usbeps bulk EP1 / EP3 data path testbench (512 B packets, both
# directions, clk asynchronous to phy_clk), see tb_usb2_ulpi_usbeps.sv.
#
#   ./run_iverilog.sh [options] [+plusargs...]   # one run
#   ./run_iverilog.sh --regress [JOBS=n]         # seed / clock / profile matrix
#
#   ./run_iverilog.sh +seed=5 +pclk_khz=250000 +len_mode=1
#   ./run_iverilog.sh --vcd +seed=5 +bytes=4096     # waveforms (FST)
#   RTL_USB=/path/to/lib/usb ./run_iverilog.sh      # another lib/usb version
#   RX_HOLD_LAST=0 ./run_iverilog.sh --regress      # usb2_phy_chirp old RX
#                  (token / handshake given at the last byte: rxerr_* fail)
#
# Options: --vcd  dump the whole run to build/<name>.fst
#          --name=N  build / log name (default tb)
# See tb_usb2_ulpi_usbeps.sv for the plusargs.
set -uo pipefail

HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
ROOT=$(cd "$HERE/../../.." && pwd)
B="$HERE/build"
mkdir -p "$B"
RTL_USB=${RTL_USB:-$ROOT/lib/usb}
MODELS="$ROOT/sym/usb2_core"

out="$B/tb_usb2_ulpi_usbeps.vvp"
compile() {
  iverilog -g2012 -Wall -Wno-timescale -Wno-implicit-dimensions -Wno-portbind \
    -I "$RTL_USB" -I "$ROOT/hw" \
    -y "$RTL_USB" -y "$ROOT/lib/cc" -y "$ROOT/lib/mem" -y "$ROOT/lib/bus" -y "$ROOT/sym/xilinx" \
    -s tb_usb2_ulpi_usbeps -P tb_usb2_ulpi_usbeps.RX_HOLD_LAST="${RX_HOLD_LAST:-1}" -o "$out" \
    "$MODELS/sim_models.v" "$MODELS/ulpi_hs_phy.sv" "$HERE/tb_usb2_ulpi_usbeps.sv" \
    > "$B/build.log" 2>&1 || { cat "$B/build.log"; exit 1; }
  grep -v "^$" "$B/build.log" | grep -iv "sorry\|timescale" | head -20
}

if [[ "${1:-}" == --regress ]]; then
  compile
  jobs=${JOBS:-8}
  # name  plusargs
  cfgs=(
    "mix125_s1    +seed=1  +pclk_khz=125000"
    "mix125_s2    +seed=2  +pclk_khz=125000"
    "mix125_s3    +seed=3  +pclk_khz=125000 +bytes=98304"
    "mix250_s4    +seed=4  +pclk_khz=250000"
    "mix250_s5    +seed=5  +pclk_khz=250000"
    "mix100_s6    +seed=6  +pclk_khz=100000"
    "mix62_s7     +seed=7  +pclk_khz=62500"
    "mix59_s8     +seed=8  +pclk_khz=59000"
    "mix161_s9    +seed=9  +pclk_khz=161130"
    "full512_125  +seed=11 +pclk_khz=125000 +len_mode=1 +src_rate=100 +snk_rate=100 +busy_pct=0 +err_pct=0 +fuzz_pct=0 +tok_pct=0 +host_gap=0"
    "full512_250  +seed=12 +pclk_khz=250000 +len_mode=1 +src_rate=100 +snk_rate=100 +busy_pct=0 +err_pct=0 +fuzz_pct=0 +tok_pct=0 +host_gap=0"
    "full512_62   +seed=13 +pclk_khz=62500  +len_mode=1 +src_rate=100 +snk_rate=100 +busy_pct=0 +err_pct=0 +fuzz_pct=0 +tok_pct=0 +host_gap=0"
    "uni_125      +seed=14 +pclk_khz=125000 +len_mode=3"
    "small_125    +seed=15 +pclk_khz=125000 +len_mode=2 +bytes=16384"
    "slowsnk_125  +seed=16 +pclk_khz=125000 +snk_rate=8 +busy_pct=40"
    "slowsrc_125  +seed=17 +pclk_khz=125000 +src_rate=5"
    "slow_both    +seed=18 +pclk_khz=100000 +src_rate=10 +snk_rate=10"
    "errors_125   +seed=19 +pclk_khz=125000 +err_pct=25 +fuzz_pct=15"
    "errors_250   +seed=20 +pclk_khz=250000 +err_pct=25 +fuzz_pct=15 +len_mode=1"
    "ctrl_125     +seed=21 +pclk_khz=125000 +ctrl_pct=10"
    "inject_125   +seed=22 +pclk_khz=125000 +tok_pct=15 +fuzz_pct=15 +err_pct=15 +ctrl_pct=10 +snk_rate=30 +ping_pct=25 +inj_cover"
    "inject_250   +seed=23 +pclk_khz=250000 +tok_pct=15 +fuzz_pct=15 +err_pct=15 +ctrl_pct=10 +snk_rate=30 +len_mode=1 +ping_pct=25 +inj_cover"
    "rxerr_125    +seed=24 +pclk_khz=125000 +rxerr_pct=12 +tok_pct=0 +fuzz_pct=0 +ctrl_pct=5 +ping_pct=20 +inj_cover"
    "rxerr_250    +seed=25 +pclk_khz=250000 +rxerr_pct=12 +tok_pct=0 +fuzz_pct=0 +ctrl_pct=5 +ping_pct=20 +len_mode=1 +inj_cover"
    "rxerr_slow   +seed=26 +pclk_khz=125000 +rxerr_pct=12 +tok_pct=0 +fuzz_pct=0 +ctrl_pct=8 +ping_pct=20 +phy_rx_end=8 +phy_tx_start=3 +inj_cover"
  )
  run_cfg() {
    local name=$1; shift
    local s; s=$(date +%s)
    (cd "$B" && vvp -n "$out" "$@" > "$B/$name.log" 2>&1)
    local res=FAIL
    grep -q "^PASS tb_usb2_ulpi_usbeps" "$B/$name.log" && res=PASS
    local err; err=$(grep -m1 "TB ERROR\|PHY ERROR" "$B/$name.log" | cut -c1-90)
    printf '%-13s %s %4ss  %s\n' "$name" "$res" "$(( $(date +%s) - s ))" "$err"
  }
  export -f run_cfg; export B out
  printf '%s\n' "${cfgs[@]}" | xargs -P "$jobs" -I{} bash -c 'run_cfg {}' | tee "$B/regress.txt"
  pass=$(grep -c " PASS " "$B/regress.txt")
  echo "----"
  echo "passed: $pass / ${#cfgs[@]}  (logs: $B/<name>.log)"
  (( pass == ${#cfgs[@]} ))
  exit
fi

name=tb
PLUSARGS=()
VVP_EXT=()
for a in "$@"; do
  case "$a" in
  --vcd)     VVP_EXT=(-fst) ;;
  --name=*)  name=${a#--name=} ;;
  -h|--help) sed -n '2,/^set /p' "$0" | sed '$d; s/^# \{0,1\}//'; exit 0 ;;
  +*)        PLUSARGS+=("$a") ;;
  *)         echo "unknown option: $a (--help)"; exit 2 ;;
  esac
done
[[ ${#VVP_EXT[@]} -gt 0 ]] && PLUSARGS+=("+dump=all" "+dumpfile=$B/$name.fst")
compile
log="$B/$name.log"
(cd "$B" && vvp -n "$out" "${VVP_EXT[@]}" "${PLUSARGS[@]}") 2>&1 | tee "$log" | grep -v "PHY: reg\["
grep -q "^PASS tb_usb2_ulpi_usbeps" "$log"
