#!/usr/bin/env bash
# Run the axis_fifo testbench over DEEP x WIDTH x EXTRA_REG x FIFO_USED_EXACT.
#
#   ./run_iverilog.sh            # full regression
#   ./run_iverilog.sh <regex>    # configurations whose name matches
#   VCD=1 ./run_iverilog.sh d256_w8_er1
set -euo pipefail

ROOT_DIR=$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)
TB_DIR="$ROOT_DIR/sym/axis_fifo"
BUILD_DIR="$TB_DIR/build/iverilog"
mkdir -p "$BUILD_DIR"

SRCS=(
  "$ROOT_DIR/lib/mem/axis_fifo.v"
  "$ROOT_DIR/lib/mem/srl_ra.v"
  "$ROOT_DIR/sym/xilinx/SRL16E.v"
  "$ROOT_DIR/sym/xilinx/SRLC32E.v"
  "$TB_DIR/tb_axis_fifo.v"
)

DEEPS=(16 32 64 96 128 192 256)
WIDTHS=(1 8 33)

CONFIGS=()
for d in "${DEEPS[@]}"; do
  for w in "${WIDTHS[@]}"; do
    for er in 1 0; do
      CONFIGS+=("d${d}_w${w}_er${er}_ex1 $d $w $er 1")
    done
  done
  # FIFO_USED_EXACT=0 only changes fifo_used; one width is enough
  CONFIGS+=("d${d}_w8_er1_ex0 $d 8 1 0")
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
  read -r name d w er ex <<<"$cfg"
  out="$BUILD_DIR/tb_$name.out"
  log="$BUILD_DIR/tb_$name.log"
  if ! iverilog -g2012 -Wall -Wno-timescale -Wno-implicit-dimensions -Wno-portbind \
      -s tb_axis_fifo \
      -P tb_axis_fifo.WIDTH="$w" -P tb_axis_fifo.DEEP="$d" \
      -P tb_axis_fifo.EXTRA_REG="$er" -P tb_axis_fifo.FIFO_USED_EXACT="$ex" \
      -o "$out" "${SRCS[@]}" > "$BUILD_DIR/tb_$name.build.log" 2>&1; then
    cat "$BUILD_DIR/tb_$name.build.log"
    fail=$((fail+1)); failed+=("$name (build)"); continue
  fi
  (cd "$BUILD_DIR" && vvp -n "$out" "${PLUSARGS[@]}") > "$log" 2>&1 || true
  if tail -n 3 "$log" | grep -q '^PASS'; then
    pass=$((pass+1))
    printf '%-18s PASS  %s\n' "$name" "$(grep -oE 'capacity=[0-9]+|used_lag_cycles=[0-9]+' "$log" | tr '\n' ' ')"
  else
    fail=$((fail+1)); failed+=("$name")
    printf '%-18s FAIL  (see %s)\n' "$name" "$log"
    grep -E 'ERROR|expected|FAIL' "$log" | head -6 | sed 's/^/    /'
  fi
done

echo "----"
echo "passed: $pass  failed: $fail"
if (( fail > 0 )); then
  printf '  %s\n' "${failed[@]}"
  exit 1
fi
