#!/usr/bin/env bash
# Run the axis_rffe_wrapper testbench over a set of parameter configurations.
#
#   ./run_iverilog.sh            # full regression
#   ./run_iverilog.sh <regex>    # configurations whose name matches
#   VCD=1 SEED=5 ./run_iverilog.sh b4_div4
set -euo pipefail

ROOT_DIR=$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)
TB_DIR="$ROOT_DIR/sym/axis_rffe_wrapper"
BUILD_DIR="$TB_DIR/build/iverilog"
mkdir -p "$BUILD_DIR"

# EXP_DIV is the expected half SCLK period in clk periods:
# BUS_SPEED / (2 * RFFE_SPEED) rounded up.
# name  BUS_COUNT BUS_SPEED RFFE_SPEED REPORT_ERROR EXP_DIV
CONFIGS=(
  "b4_div4        4  100000000 12500000 1  4"
  "b4_div3_26m    4  125000000 26000000 1  3"
  "b4_div1        4   50000000 26000000 1  1"
  "b4_div63_1m    4  125000000  1000000 1 63"
  "b1_div2        1  100000000 25000000 1  2"
  "b16_div2       16 100000000 25000000 1  2"
  "b3_div5_noerr  3  100000000 11000000 0  5"
)
SEED=${SEED:-1}

if [[ -n "${1:-}" ]]; then
  sel=()
  for cfg in "${CONFIGS[@]}"; do [[ "${cfg%% *}" =~ $1 ]] && sel+=("$cfg"); done
  CONFIGS=("${sel[@]}")
fi

PLUSARGS=()
[[ -n "${VCD:-}" ]] && PLUSARGS+=("+vcd")

SRCS=(
  "$ROOT_DIR/lib/rffe/axis_rffe_smaster.v"
  "$ROOT_DIR/lib/rffe/axis_rffe_wrapper.v"
  "$ROOT_DIR/sym/lib/rffe_slave_sym.v"
  "$TB_DIR/tb_axis_rffe_wrapper.sv"
)

pass=0
fail=0
failed=()
for cfg in "${CONFIGS[@]}"; do
  read -r name buses bus_speed rffe_speed errset div <<<"$cfg"
  out="$BUILD_DIR/tb_$name.out"
  log="$BUILD_DIR/tb_$name.log"
  if ! iverilog -g2012 -Wall -Wno-timescale \
      -s tb_axis_rffe_wrapper \
      -P tb_axis_rffe_wrapper.BUS_COUNT="$buses" \
      -P tb_axis_rffe_wrapper.BUS_SPEED="$bus_speed" \
      -P tb_axis_rffe_wrapper.RFFE_SPEED="$rffe_speed" \
      -P tb_axis_rffe_wrapper.REPORT_ERROR="$errset" \
      -P tb_axis_rffe_wrapper.EXP_DIV="$div" \
      -P tb_axis_rffe_wrapper.SEED="$SEED" \
      -o "$out" "${SRCS[@]}" > "$BUILD_DIR/tb_$name.build.log" 2>&1; then
    cat "$BUILD_DIR/tb_$name.build.log"
    fail=$((fail+1)); failed+=("$name (build)"); continue
  fi
  (cd "$BUILD_DIR" && vvp -n "$out" "${PLUSARGS[@]}") > "$log" 2>&1 || true
  if tail -n 3 "$log" | grep -q '^PASS'; then
    pass=$((pass+1)); printf '%-16s PASS  %s\n' "$name" "$(grep '^commands:' "$log")"
  else
    fail=$((fail+1)); failed+=("$name")
    printf '%-16s FAIL  (see %s)\n' "$name" "$log"
    grep -E 'ERROR|FAIL' "$log" | head -6 | sed 's/^/    /'
  fi
done

echo "----"
echo "passed: $pass  failed: $fail"
if (( fail > 0 )); then
  printf '  %s\n' "${failed[@]}"
  exit 1
fi
