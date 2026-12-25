#!/usr/bin/env bash
# Run the usb2_phy_chirp testbench (ULPI PHY + USB line model), one
# simulation per scenario, in parallel.
#
#   ./run_iverilog.sh            # all scenarios
#   ./run_iverilog.sh <regex>    # scenarios whose name matches
#   VCD=1 ./run_iverilog.sh hs_chirp
#   RTL=/path/to/usb2_phy_chirp.v ./run_iverilog.sh   # another RTL version
set -uo pipefail

ROOT_DIR=$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)
TB_DIR="$ROOT_DIR/sym/usb2_phy_chirp"
BUILD_DIR="$TB_DIR/build/iverilog"
mkdir -p "$BUILD_DIR"

TESTS=(hs_chirp hs_from_susp hs_reset_again hs_susp_resume fs_host
       usb2_disabled fs_susp_reset bad_chirp_short bad_chirp_2kj bad_chirp_late bad_chirp_se0
       collide_tx collide_regw collide_rx tx_ready_gap)
if [[ -n "${1:-}" ]]; then
  sel=()
  for t in "${TESTS[@]}"; do [[ "$t" =~ $1 ]] && sel+=("$t"); done
  TESTS=("${sel[@]}")
fi

RTL=${RTL:-$ROOT_DIR/lib/usb/usb2_phy_chirp.v}
SRCS=(
  "$RTL"
  "$ROOT_DIR/lib/usb/usb_crc16_8_invr.v"
  "$ROOT_DIR/lib/usb/usb_crc5_11_inv.v"
  "$TB_DIR/ulpi_phy_model.sv"
  "$TB_DIR/tb_usb2_phy_chirp.sv"
)
out="$BUILD_DIR/tb_usb2_phy_chirp.out"
if ! iverilog -g2012 -Wall -Wno-timescale -Wno-implicit-dimensions \
    -I "$ROOT_DIR/lib/usb" -s tb_usb2_phy_chirp -o "$out" "${SRCS[@]}" \
    > "$BUILD_DIR/build.log" 2>&1; then
  cat "$BUILD_DIR/build.log"; exit 1
fi
grep -v "^$" "$BUILD_DIR/build.log" | grep -iv "sorry\|timescale" | head -20

PLUSARGS=()
[[ -n "${VCD:-}" ]] && PLUSARGS+=("+vcd")

run_one() {
  local t=$1
  (cd "$BUILD_DIR" && vvp -n "$out" "+test=$t" "${PLUSARGS[@]}") > "$BUILD_DIR/$t.log" 2>&1
}
for t in "${TESTS[@]}"; do run_one "$t" & done
wait

pass=0; fail=0; failed=()
for t in "${TESTS[@]}"; do
  log="$BUILD_DIR/$t.log"
  if grep -q "^PASS $t" "$log"; then
    pass=$((pass+1)); printf '%-16s PASS\n' "$t"
  else
    fail=$((fail+1)); failed+=("$t")
    printf '%-16s FAIL  (%s)\n' "$t" "$log"
    grep -E 'ERROR|FAIL' "$log" | sort | uniq -c | sort -rn | head -6 | sed 's/^/    /'
  fi
done
echo "----"
echo "passed: $pass  failed: $fail"
(( fail == 0 ))
