#!/usr/bin/env bash
# Run the axis_fifo_pkt testbench over DEEP x EXTRA_REG x ALLOW_ON_FULL x WIDTH.
#
#   ./run_iverilog.sh            # full regression
#   ./run_iverilog.sh <regex>    # configurations whose name matches
#   VCD=1 ./run_iverilog.sh d16_w8_er1_a1
set -euo pipefail

ROOT_DIR=$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)
TB_DIR="$ROOT_DIR/sym/axis_fifo_pkt"
BUILD_DIR="$TB_DIR/build/iverilog"
mkdir -p "$BUILD_DIR"

SRCS=(
  "$ROOT_DIR/lib/mem/axis_fifo_pkt.v"
  "$ROOT_DIR/lib/mem/axis_fifo.v"
  "$ROOT_DIR/lib/mem/srl_ra.v"
  "$ROOT_DIR/sym/xilinx/SRL16E.v"
  "$ROOT_DIR/sym/xilinx/SRLC32E.v"
  "$TB_DIR/tb_axis_fifo_pkt.v"
)

CONFIGS=()
for d in 16 32 64 96 128 256; do
  for er in 1 0; do
    for a in 1 0; do
      CONFIGS+=("d${d}_w8_er${er}_a${a} $d 8 $er $a")
    done
  done
done
for w in 1 33; do
  CONFIGS+=("d16_w${w}_er1_a1 16 $w 1 1")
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
  read -r name d w er a <<<"$cfg"
  out="$BUILD_DIR/tb_$name.out"
  log="$BUILD_DIR/tb_$name.log"
  if ! iverilog -g2012 -Wall -Wno-timescale -Wno-implicit-dimensions -Wno-portbind \
      -s tb_axis_fifo_pkt \
      -P tb_axis_fifo_pkt.WIDTH="$w" -P tb_axis_fifo_pkt.DEEP="$d" \
      -P tb_axis_fifo_pkt.EXTRA_REG="$er" -P tb_axis_fifo_pkt.ALLOW_ON_FULL="$a" \
      -o "$out" "${SRCS[@]}" > "$BUILD_DIR/tb_$name.build.log" 2>&1; then
    cat "$BUILD_DIR/tb_$name.build.log"
    fail=$((fail+1)); failed+=("$name (build)"); continue
  fi
  (cd "$BUILD_DIR" && vvp -n "$out" "${PLUSARGS[@]}") > "$log" 2>&1 || true
  if tail -n 3 "$log" | grep -q '^PASS'; then
    pass=$((pass+1)); printf '%-16s PASS\n' "$name"
  else
    fail=$((fail+1)); failed+=("$name")
    printf '%-16s FAIL  (see %s)\n' "$name" "$log"
    grep -E 'ERROR|expected|FAIL' "$log" | head -4 | sed 's/^/    /'
  fi
done

echo "----"
echo "passed: $pass  failed: $fail"
if (( fail > 0 )); then
  printf '  %s\n' "${failed[@]}"
  exit 1
fi
