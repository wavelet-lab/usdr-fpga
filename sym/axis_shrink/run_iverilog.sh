#!/usr/bin/env bash
# Run the axis_shrink testbench over WIDTH x SHRINK.
#
#   ./run_iverilog.sh            # full regression
#   ./run_iverilog.sh <regex>    # configurations whose name matches
#   VCD=1 ./run_iverilog.sh w8_f3
set -euo pipefail

ROOT_DIR=$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)
TB_DIR="$ROOT_DIR/sym/axis_shrink"
BUILD_DIR="$TB_DIR/build/iverilog"
mkdir -p "$BUILD_DIR"

FACTORS=(1 2 3 4 8)
NARROW_WIDTHS=(1 8 12)

CONFIGS=()
for f in "${FACTORS[@]}"; do
  for nw in "${NARROW_WIDTHS[@]}"; do
    CONFIGS+=("w$((nw * f))_f${f} $((nw * f)) $f")   # WIDTH = wide input width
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
  read -r name w f <<<"$cfg"
  out="$BUILD_DIR/tb_$name.out"
  log="$BUILD_DIR/tb_$name.log"
  if ! iverilog -g2012 -Wall -Wno-timescale -Wno-implicit-dimensions \
      -s tb_axis_shrink -P tb_axis_shrink.WIDTH="$w" -P tb_axis_shrink.SHRINK="$f" \
      -o "$out" "$ROOT_DIR/lib/mem/axis_shrink.v" "$TB_DIR/tb_axis_shrink.v" \
      > "$BUILD_DIR/tb_$name.build.log" 2>&1; then
    cat "$BUILD_DIR/tb_$name.build.log"
    fail=$((fail+1)); failed+=("$name (build)"); continue
  fi
  (cd "$BUILD_DIR" && vvp -n "$out" "${PLUSARGS[@]}") > "$log" 2>&1 || true
  if tail -n 3 "$log" | grep -q '^PASS'; then
    pass=$((pass+1)); printf '%-10s PASS\n' "$name"
  else
    fail=$((fail+1)); failed+=("$name")
    printf '%-10s FAIL  (see %s)\n' "$name" "$log"
    grep -E 'ERROR|expected|FAIL' "$log" | head -4 | sed 's/^/    /'
  fi
done

echo "----"
echo "passed: $pass  failed: $fail"
if (( fail > 0 )); then
  printf '  %s\n' "${failed[@]}"
  exit 1
fi
