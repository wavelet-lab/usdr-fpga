#!/usr/bin/env bash
# Run the axis_rffe_smaster testbench over a set of parameter configurations.
#
#   ./run_iverilog.sh            # full regression
#   ./run_iverilog.sh <regex>    # configurations whose name matches
#   VCD=1 SEED=5 ./run_iverilog.sh div2_b4
set -euo pipefail

ROOT_DIR=$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)
TB_DIR="$ROOT_DIR/sym/axis_rffe_smaster"
BUILD_DIR="$TB_DIR/build/iverilog"
mkdir -p "$BUILD_DIR"

# name  BUS_COUNT CLOCK_DIV DATA_WR_COUNT DATA_RD_COUNT NOTIFY_ALL ERROR_SET
CONFIGS=(
  "div2_b4        4 2  4  4 0 1"
  "div1_b4        4 1  4  4 0 1"
  "div3_b2        2 3  4  4 0 1"
  "div8_b1        1 8  4  4 0 1"
  "div2_b3_notify 3 2  4  4 1 1"
  "div1_b4_noerr  4 1  4  4 0 0"
  "div2_b2_notify_noerr 2 2 2 2 1 0"
  "div1_b1_w1_r1  1 1  1  1 0 1"
  "div2_b4_w2_r8  4 2  2  8 0 1"
  "div1_b2_w17_r16 2 1 17 16 1 1"
  "div5_b4_w3_r3  4 5  3  3 0 1"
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
  "$ROOT_DIR/sym/lib/rffe_slave_sym.v"
  "$TB_DIR/tb_axis_rffe_smaster.sv"
)

pass=0
fail=0
failed=()
for cfg in "${CONFIGS[@]}"; do
  read -r name buses div wr rd notify errset <<<"$cfg"
  out="$BUILD_DIR/tb_$name.out"
  log="$BUILD_DIR/tb_$name.log"
  if ! iverilog -g2012 -Wall -Wno-timescale \
      -s tb_axis_rffe_smaster \
      -P tb_axis_rffe_smaster.BUS_COUNT="$buses" \
      -P tb_axis_rffe_smaster.CLOCK_DIV="$div" \
      -P tb_axis_rffe_smaster.DATA_WR_COUNT="$wr" \
      -P tb_axis_rffe_smaster.DATA_RD_COUNT="$rd" \
      -P tb_axis_rffe_smaster.NOTIFY_ALL="$notify" \
      -P tb_axis_rffe_smaster.ERROR_SET="$errset" \
      -P tb_axis_rffe_smaster.SEED="$SEED" \
      -o "$out" "${SRCS[@]}" > "$BUILD_DIR/tb_$name.build.log" 2>&1; then
    cat "$BUILD_DIR/tb_$name.build.log"
    fail=$((fail+1)); failed+=("$name (build)"); continue
  fi
  (cd "$BUILD_DIR" && vvp -n "$out" "${PLUSARGS[@]}") > "$log" 2>&1 || true
  if tail -n 3 "$log" | grep -q '^PASS'; then
    pass=$((pass+1)); printf '%-22s PASS  %s\n' "$name" "$(grep '^commands:' "$log")"
  else
    fail=$((fail+1)); failed+=("$name")
    printf '%-22s FAIL  (see %s)\n' "$name" "$log"
    grep -E 'ERROR|FAIL' "$log" | head -6 | sed 's/^/    /'
  fi
done

echo "----"
echo "passed: $pass  failed: $fail"
if (( fail > 0 )); then
  printf '  %s\n' "${failed[@]}"
  exit 1
fi
