#!/usr/bin/env bash
# Unit test of lib/mem/ram_sxp.v on the Xilinx distributed-RAM primitives.
# Sweeps ULTRA_SCALE x MODE_SDP x ADDR_WIDTH x DATA_WIDTH.
#
#   ./run_iverilog.sh
#
# Needs the Vivado unisim library: set XILINX_VIVADO, or it is looked up
# under /tools/Xilinx.
set -euo pipefail

ROOT_DIR=$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)
TB_DIR="$ROOT_DIR/sym/ram_sxp"
BUILD_DIR="$TB_DIR/build/iverilog"
mkdir -p "$BUILD_DIR"

UNISIM_SRC=""
for d in "${XILINX_VIVADO:-}" /tools/Xilinx/Vivado/* /tools/Xilinx/20*; do
  if [[ -n "$d" && -f "$d/data/verilog/src/glbl.v" ]]; then
    UNISIM_SRC="$d/data/verilog/src"
  fi
done
if [[ -z "$UNISIM_SRC" ]]; then
  echo "Vivado unisim library not found (set XILINX_VIVADO)"; exit 2
fi

# Combinations ram_sxp does not implement (instantiates
# unsupported_dpram_configuration):
#   UltraScale SDP with ADDR_WIDTH > 8, anything with ADDR_WIDTH > 8
ADDR_WIDTHS=(1 2 3 4 5 6 7 8)
DATA_WIDTHS=(1 3 4 7 8 14 20)

pass=0
fail=0
failed=()
for us in 0 1; do
  for sdp in 1 0; do
    for aw in "${ADDR_WIDTHS[@]}"; do
      for dw in "${DATA_WIDTHS[@]}"; do
        name="us${us}_sdp${sdp}_aw${aw}_dw${dw}"
        out="$BUILD_DIR/$name.out"
        # Verilog-2005: ram_sxp.v uses 'do' as an identifier (an SV keyword)
        if ! iverilog -g2005 -Wno-timescale -Wno-portbind -s tb_ram_sxp -s glbl \
            -P tb_ram_sxp.DATA_WIDTH="$dw" -P tb_ram_sxp.ADDR_WIDTH="$aw" \
            -P tb_ram_sxp.ULTRA_SCALE="$us" -P tb_ram_sxp.MODE_SDP="$sdp" \
            -y "$UNISIM_SRC/unisims" -I "$UNISIM_SRC" "$UNISIM_SRC/glbl.v" \
            -o "$out" "$ROOT_DIR/lib/mem/ram_sxp.v" "$TB_DIR/tb_ram_sxp.v" \
            > "$BUILD_DIR/$name.build.log" 2>&1; then
          fail=$((fail+1)); failed+=("$name (build)")
          continue
        fi
        res=$(cd "$BUILD_DIR" && vvp -n "$out" | grep -E '^(PASS|FAIL)' || true)
        if [[ "$res" == PASS* ]]; then
          pass=$((pass+1))
        else
          fail=$((fail+1)); failed+=("$name: $res")
        fi
      done
    done
    printf 'ULTRA_SCALE=%s MODE_SDP=%s  passed so far: %d  failed: %d\n' "$us" "$sdp" "$pass" "$fail"
  done
done

echo "----"
echo "passed: $pass  failed: $fail"
if (( fail > 0 )); then
  printf '  %s\n' "${failed[@]}"
  exit 1
fi
