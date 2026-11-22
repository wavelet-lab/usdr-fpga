#!/usr/bin/env bash
# Run the axis_cc_fifo testbench over a sweep of parameters / clock ratios.
#
#   ./run_iverilog.sh            # full regression
#   ./run_iverilog.sh quick      # a single default configuration
#   ./run_iverilog.sh <regex>    # configurations whose name matches
#   VCD=1 ./run_iverilog.sh quick
#
# RAM column:
#   sym  - generic behavioural RAM (sym/lib/ram_sxp_sym.v, -DSYM)
#   us0  - Xilinx primitives from ram_sxp.v with ULTRA_SCALE=0 (RAM32M/RAM64M)
#   us1  - Xilinx primitives from ram_sxp.v with ULTRA_SCALE=1 (RAM32M16/RAM64M8/...)
# us0/us1 need the Vivado unisim library: set XILINX_VIVADO, or it is looked up
# under /tools/Xilinx. Without it those configurations are skipped.
set -euo pipefail

ROOT_DIR=$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)
TB_DIR="$ROOT_DIR/sym/axis_cc_fifo"
BUILD_DIR="$TB_DIR/build/iverilog"
mkdir -p "$BUILD_DIR"

SRCS=(
  "$ROOT_DIR/lib/cc/axis_cc_fifo.v"
  "$ROOT_DIR/lib/cc/cc_counter.v"
  "$ROOT_DIR/lib/cc/synchronizer.v"
  "$ROOT_DIR/lib/bus/axis_opt_pipeline.v"
  "$ROOT_DIR/lib/mem/axis_fifo_trd.v"
  "$ROOT_DIR/lib/mem/ram_sxp.v"
  "$TB_DIR/tb_axis_cc_fifo.v"
)

UNISIM_SRC=""
for d in "${XILINX_VIVADO:-}" /tools/Xilinx/Vivado/* /tools/Xilinx/20*; do
  if [[ -n "$d" && -f "$d/data/verilog/src/glbl.v" ]]; then
    UNISIM_SRC="$d/data/verilog/src"
  fi
done

# name : RAM WIDTH DEEP DATA_PIPELINE RX_READY_PIPELINE RX_VALID_PIPELINE_S ASYNC_RESET RX_HALF TX_HALF
CONFIGS=(
  "default_rx_slow   sym 32 32 1 1 0 0 5.0  3.7"
  "default_rx_fast   sym 32 32 1 1 0 0 2.1  5.3"
  "same_freq         sym 16 16 1 1 0 0 4.0  4.0"
  "deep8_async_rst   sym 16  8 1 1 0 1 3.3  4.9"
  "deep4             sym 8   4 1 1 0 0 4.4  2.9"
  "deep2             sym 8   2 1 1 0 0 4.4  2.9"
  "no_ready_pipe     sym 16 16 1 0 0 0 5.0  3.1"
  "no_data_pipe      sym 16 16 0 1 0 0 3.1  5.0"
  "no_pipes          sym 16 16 0 0 0 0 5.0  1.7"
  "valid_pipe        sym 16 16 1 1 1 0 2.5  6.1"
  "valid_pipe_nodp   sym 16 16 0 1 1 0 6.1  2.5"
  "deep64            sym 24 64 1 1 0 0 1.9  7.3"
  "deep128           sym 12 128 1 1 0 0 3.0 2.0"
  "ratio_10x         sym 16 16 1 1 0 0 10.0 1.0"
  "ratio_0.1x        sym 16 16 1 1 0 0 1.0 10.0"
)

# Real Xilinx distributed-RAM primitives, 7-series and UltraScale:
#   DEEP 16/32 -> RAM32M / RAM32M16, 64 -> RAM64M / RAM64M8,
#   128/256 -> banked RAM64M (7-series) / RAM128X1D, RAM256X1D (UltraScale).
for us in 0 1; do
  for d in 16 32 64 128 256; do
    CONFIGS+=("us${us}_deep${d}_rxslow us${us} 20 $d 1 1 0 0 4.1 2.7")
    CONFIGS+=("us${us}_deep${d}_rxfast us${us} 20 $d 1 1 0 0 2.3 5.9")
  done
done

if [[ "${1:-}" == "quick" ]]; then
  CONFIGS=("${CONFIGS[0]}")
elif [[ -n "${1:-}" ]]; then
  sel=()
  for cfg in "${CONFIGS[@]}"; do [[ "${cfg%% *}" =~ $1 ]] && sel+=("$cfg"); done
  CONFIGS=("${sel[@]}")
fi

PLUSARGS=()
[[ -n "${VCD:-}" ]] && PLUSARGS+=("+vcd")

pass=0
fail=0
skip=0
failed=()
for cfg in "${CONFIGS[@]}"; do
  read -r name ram w d dp rp vp ar rh th <<<"$cfg"
  out="$BUILD_DIR/tb_$name.out"
  log="$BUILD_DIR/tb_$name.log"

  case "$ram" in
    sym)
      ram_args=(-DSYM -P tb_axis_cc_fifo.ULTRA_SCALE=0 "$ROOT_DIR/sym/lib/ram_sxp_sym.v") ;;
    us0|us1)
      if [[ -z "$UNISIM_SRC" ]]; then
        printf '%-20s SKIP  (Vivado unisims not found)\n' "$name"; skip=$((skip+1)); continue
      fi
      ram_args=(-P tb_axis_cc_fifo.ULTRA_SCALE="${ram#us}" -s glbl
                -y "$UNISIM_SRC/unisims" -I "$UNISIM_SRC" "$UNISIM_SRC/glbl.v") ;;
    *) echo "bad RAM model '$ram' in $name"; exit 2 ;;
  esac

  # Verilog-2005: ram_sxp.v uses 'do' as an identifier (an SV keyword)
  iverilog -g2005 -Wall -Wno-timescale -Wno-implicit-dimensions -Wno-portbind \
    -s tb_axis_cc_fifo \
    -P tb_axis_cc_fifo.WIDTH="$w" \
    -P tb_axis_cc_fifo.DEEP="$d" \
    -P tb_axis_cc_fifo.DATA_PIPELINE="$dp" \
    -P tb_axis_cc_fifo.RX_READY_PIPELINE="$rp" \
    -P tb_axis_cc_fifo.RX_VALID_PIPELINE_S="$vp" \
    -P tb_axis_cc_fifo.ASYNC_RESET="$ar" \
    -P tb_axis_cc_fifo.RX_HALF_PERIOD="$rh" \
    -P tb_axis_cc_fifo.TX_HALF_PERIOD="$th" \
    "${ram_args[@]}" \
    -o "$out" "${SRCS[@]}" > "$BUILD_DIR/tb_$name.build.log" 2>&1 || {
      cat "$BUILD_DIR/tb_$name.build.log"; fail=$((fail+1)); failed+=("$name (build)"); continue; }
  (cd "$BUILD_DIR" && vvp -n "$out" "${PLUSARGS[@]}") > "$log" 2>&1 || true
  if tail -n 3 "$log" | grep -q '^PASS'; then
    pass=$((pass+1))
    printf '%-20s PASS  %s\n' "$name" "$(grep -o 'capacity.*' "$log" | head -1)"
  else
    fail=$((fail+1)); failed+=("$name")
    printf '%-20s FAIL  (see %s)\n' "$name" "$log"
    grep -E 'ERROR|expected|FAIL' "$log" | head -8 | sed 's/^/    /'
  fi
done

echo "----"
echo "passed: $pass  failed: $fail  skipped: $skip"
if (( fail > 0 )); then
  printf '  %s\n' "${failed[@]}"
  exit 1
fi
