#!/usr/bin/env bash
# Run the data_expander testbench.
#   syn_*  : synthetic source with an exact lookahead,
#            CH_COUNT x DATA_WIDTH x SKIP_LOW_BITS (every cfg_expand mode per run)
#   unp_*  : driven by the real data_unpacker2 (16-bit, 12-bit, 3x16 formats);
#            also checks that the unpacker honours the s_in_nxt_* contract.
#            Non-last beats carry the packet's final lbcnt, like data_packeter_rb.
#
#   ./run_iverilog.sh            # full regression
#   ./run_iverilog.sh <regex>    # configurations whose name matches
#   VCD=1 ./run_iverilog.sh syn_ch4_dw16_s1
set -euo pipefail

ROOT_DIR=$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)
TB_DIR="$ROOT_DIR/sym/data_expander"
BUILD_DIR="$TB_DIR/build/iverilog"
mkdir -p "$BUILD_DIR"

CONFIGS=()
for ch in 2 4 8 16; do
  for dw in 12 16; do
    for s in 0 1; do
      CONFIGS+=("syn_ch${ch}_dw${dw}_s${s} $ch $dw $s 0")
    done
  done
done
CONFIGS+=("unp_ch4_dw16_s1 4 16 1 0" "unp_ch8_dw16_s1 8 16 1 0" "unp_ch4_dw16_s0 4 16 0 0")
for i in "${!CONFIGS[@]}"; do
  [[ "${CONFIGS[$i]}" == unp_* ]] && CONFIGS[$i]="${CONFIGS[$i]% 0} 1"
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
  read -r name ch dw s unp <<<"$cfg"
  out="$BUILD_DIR/tb_$name.out"
  log="$BUILD_DIR/tb_$name.log"
  if ! iverilog -g2012 -Wall -Wno-timescale -Wno-implicit-dimensions \
      -s tb_data_expander -P tb_data_expander.CH_COUNT="$ch" -P tb_data_expander.DATA_WIDTH="$dw" \
      -P tb_data_expander.SKIP_LOW_BITS="$s" -P tb_data_expander.SRC_UNPACKER="$unp" \
      -o "$out" "$ROOT_DIR/lib/fe/data_expander.v" "$ROOT_DIR/lib/fe/data_unpacker2.v" "$TB_DIR/tb_data_expander.v" \
      > "$BUILD_DIR/tb_$name.build.log" 2>&1; then
    cat "$BUILD_DIR/tb_$name.build.log"
    fail=$((fail+1)); failed+=("$name (build)"); continue
  fi
  (cd "$BUILD_DIR" && vvp -n "$out" "${PLUSARGS[@]}") > "$log" 2>&1 || true
  if tail -n 3 "$log" | grep -q '^PASS'; then
    pass=$((pass+1)); printf '%-18s PASS\n' "$name"
  else
    fail=$((fail+1)); failed+=("$name")
    printf '%-18s FAIL  (see %s)\n' "$name" "$log"
    grep -E 'ERROR|expected' "$log" | head -4 | sed 's/^/    /'
  fi
done

echo "----"
echo "passed: $pass  failed: $fail"
if (( fail > 0 )); then
  printf '  %s\n' "${failed[@]}"
  exit 1
fi
