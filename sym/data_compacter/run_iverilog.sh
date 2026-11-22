#!/usr/bin/env bash
# Run the data_compacter testbench over CH_COUNT x DATA_WIDTH
# (every cfg_compact mode is exercised inside each run).
#
#   ./run_iverilog.sh            # full regression
#   ./run_iverilog.sh <regex>    # configurations whose name matches
#   VCD=1 ./run_iverilog.sh ch4_dw16
set -euo pipefail

ROOT_DIR=$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)
TB_DIR="$ROOT_DIR/sym/data_compacter"
BUILD_DIR="$TB_DIR/build/iverilog"
mkdir -p "$BUILD_DIR"

CHANS=(2 4 8 16)
WIDTHS=(12 16)

CONFIGS=()
for ch in "${CHANS[@]}"; do
  for dw in "${WIDTHS[@]}"; do
    CONFIGS+=("ch${ch}_dw${dw} $ch $dw")
  done
done

if [[ -n "${1:-}" ]]; then
  sel=()
  for cfg in "${CONFIGS[@]}"; do [[ "${cfg%% *}" =~ $1 ]] && sel+=("$cfg"); done
  CONFIGS=("${sel[@]}")
fi

PLUSARGS=()
[[ -n "${VCD:-}" ]] && PLUSARGS+=("+vcd")

pass=0
fail=0
failed=()
for cfg in "${CONFIGS[@]}"; do
  read -r name ch dw <<<"$cfg"
  out="$BUILD_DIR/tb_$name.out"
  log="$BUILD_DIR/tb_$name.log"
  if ! iverilog -g2012 -Wall -Wno-timescale -Wno-implicit-dimensions \
      -s tb_data_compacter -P tb_data_compacter.CH_COUNT="$ch" -P tb_data_compacter.DATA_WIDTH="$dw" \
      -o "$out" "$ROOT_DIR/lib/fe/data_compacter.v" "$TB_DIR/tb_data_compacter.v" \
      > "$BUILD_DIR/tb_$name.build.log" 2>&1; then
    cat "$BUILD_DIR/tb_$name.build.log"
    fail=$((fail+1)); failed+=("$name (build)"); continue
  fi
  (cd "$BUILD_DIR" && vvp -n "$out" "${PLUSARGS[@]}") > "$log" 2>&1 || true
  if tail -n 3 "$log" | grep -q '^PASS'; then
    pass=$((pass+1)); printf '%-12s PASS\n' "$name"
  else
    fail=$((fail+1)); failed+=("$name")
    printf '%-12s FAIL  (see %s)\n' "$name" "$log"
    grep -E 'ERROR|expected|got' "$log" | head -6 | sed 's/^/    /'
  fi
done

echo "----"
echo "passed: $pass  failed: $fail"
if (( fail > 0 )); then
  printf '  %s\n' "${failed[@]}"
  exit 1
fi
