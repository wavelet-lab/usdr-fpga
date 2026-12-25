#!/usr/bin/env bash
# Run the fe_ext_rx testbench for several RAW_CHANS values (every packing
# mode and compaction is exercised inside each run).
#
#   ./run_iverilog.sh            # full regression
#   ./run_iverilog.sh <regex>    # configurations whose name matches
#   VCD=1 SEED=5 ./run_iverilog.sh ch8
set -euo pipefail

ROOT_DIR=$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)
TB_DIR="$ROOT_DIR/sym/fe_ext_rx"
BUILD_DIR="$TB_DIR/build/iverilog"
mkdir -p "$BUILD_DIR"

CONFIGS=("ch4 4" "ch8 8" "ch16 16")
SEED=${SEED:-1}

if [[ -n "${1:-}" ]]; then
  sel=()
  for cfg in "${CONFIGS[@]}"; do [[ "${cfg%% *}" =~ $1 ]] && sel+=("$cfg"); done
  CONFIGS=("${sel[@]}")
fi

PLUSARGS=()
[[ -n "${VCD:-}" ]] && PLUSARGS+=("+vcd")

SRCS=(
  "$ROOT_DIR/lib/fe/fe_ext_rx.v"
  "$ROOT_DIR/lib/fe/data_shuffle2.v"
  "$ROOT_DIR/lib/fe/data_compacter.v"
  "$ROOT_DIR/lib/fe/data_packer.v"
  "$ROOT_DIR/lib/bus/axis_opt_pipeline.v"
  "$ROOT_DIR/lib/cc/axis_opt_cc_fifo.v"
  "$ROOT_DIR/sym/lib/fe_ext_rx_tb_lib.v"
  "$TB_DIR/tb_fe_ext_rx.v"
)

pass=0
fail=0
failed=()
for cfg in "${CONFIGS[@]}"; do
  read -r name ch <<<"$cfg"
  out="$BUILD_DIR/tb_$name.out"
  log="$BUILD_DIR/tb_$name.log"
  if ! iverilog -g2012 -Wall -Wno-timescale -Wno-implicit-dimensions -Wno-portbind \
      -I "$ROOT_DIR/hw" -I "$ROOT_DIR/sym/lib" \
      -s tb_fe_ext_rx -P tb_fe_ext_rx.RAW_CHANS="$ch" -P tb_fe_ext_rx.SEED="$SEED" \
      -o "$out" "${SRCS[@]}" > "$BUILD_DIR/tb_$name.build.log" 2>&1; then
    cat "$BUILD_DIR/tb_$name.build.log"
    fail=$((fail+1)); failed+=("$name (build)"); continue
  fi
  (cd "$BUILD_DIR" && vvp -n "$out" "${PLUSARGS[@]}") > "$log" 2>&1 || true
  if tail -n 3 "$log" | grep -q '^PASS'; then
    pass=$((pass+1)); printf '%-6s PASS\n' "$name"
  else
    fail=$((fail+1)); failed+=("$name")
    printf '%-6s FAIL  (see %s)\n' "$name" "$log"
    grep -E 'ERROR' "$log" | head -6 | sed 's/^/    /'
  fi
done

echo "----"
echo "passed: $pass  failed: $fail"
if (( fail > 0 )); then
  printf '  %s\n' "${failed[@]}"
  exit 1
fi
