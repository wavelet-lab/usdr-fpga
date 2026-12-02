#!/usr/bin/env bash
# Run the reconf_dsp_fir handshake testbench: every microcode program x traffic mix.
#
#   ./run_iverilog.sh            # full regression (runs in parallel, JOBS=nproc)
#   ./run_iverilog.sh <regex>    # configurations whose name matches, e.g. 'x64' or 'otog'
#   JOBS=4 ./run_iverilog.sh
#   VCD=1 ./run_iverilog.sh x64_otog11
#   EXT_RANGE=0 ./run_iverilog.sh  # build the DUT with EXT_RANGE=0 (default: RTL default)
#   MULTIPLEX_BITS=2 ./run_iverilog.sh  # 4 time-multiplexed channels
set -euo pipefail

ROOT_DIR=$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)
TB_DIR="$ROOT_DIR/sym/reconf_dsp_fir"
BUILD_DIR="$TB_DIR/build/iverilog"
mkdir -p "$BUILD_DIR"
JOBS=${JOBS:-$(nproc)}

# name UCODE RATIO
UCODES=(
  "x2    0  2"
  "x2_S  1  2"
  "x2_7  2  2"
  "x4    3  4"
  "x8    4  8"
  "x16   5 16"
  "x32   6 32"
  "x64   7 64"
)

# name plusargs
TRAFFIC=(
  "cont       +omode=0"
  "orand50    +omode=1 +opct=50 +seed=3"
  "orand10    +omode=1 +opct=10 +seed=4"
  "orand90    +omode=1 +opct=90 +seed=5"
  "otog11     +omode=2 +pon=1 +poff=1"
  "otog12     +omode=2 +pon=1 +poff=2"
  "otog23     +omode=2 +pon=2 +poff=3"
  "otog5_17   +omode=2 +pon=5 +poff=17"
  "otog31     +omode=2 +pon=3 +poff=1"
  "oburst     +omode=3 +pon=40 +opct=30 +seed=7"
  "ophase     +omode=4 +pon=1 +poff=3"
  "igap30     +omode=0 +imode=1 +ipct=30 +seed=9"
  "mix60_50   +omode=1 +opct=60 +imode=1 +ipct=50 +seed=11"
  "mixtog_80  +omode=2 +pon=1 +poff=1 +imode=1 +ipct=80 +seed=12"
  "mix30_95   +omode=1 +opct=30 +imode=1 +ipct=95 +seed=13"
)

SRCS=(
  "$ROOT_DIR/lib/dsp/reconf_dsp_fir.v"
  "$ROOT_DIR/lib/dsp/reconf_dsp_elem.v"
  "$ROOT_DIR/lib/mem/srl_ra.v"
  "$ROOT_DIR/lib/mem/axis_fifo_trd.v"
  "$ROOT_DIR/lib/bus/axis_opt_pipeline.v"
  "$ROOT_DIR/lib/xilinx/dsp48e1_pipeline.v"
  "$ROOT_DIR/lib/xilinx/dsp48e2_pipeline.v"
  "$ROOT_DIR/sym/xilinx/DSP48E1.v"
  "$ROOT_DIR/sym/xilinx/SRL16E.v"
  "$ROOT_DIR/sym/xilinx/SRLC32E.v"
  "$TB_DIR/tb_reconf_dsp_fir.v"
)

# build one binary per program
for u in "${UCODES[@]}"; do
  read -r uname uid ratio <<<"$u"
  if ! iverilog -g2012 -DSYM -I"$TB_DIR" -s tb_reconf_dsp_fir \
      -P tb_reconf_dsp_fir.UCODE="$uid" -P tb_reconf_dsp_fir.RATIO="$ratio" ${EXT_RANGE:+-P tb_reconf_dsp_fir.EXT_RANGE="$EXT_RANGE"} ${MULTIPLEX_BITS:+-P tb_reconf_dsp_fir.MULTIPLEX_BITS="$MULTIPLEX_BITS"} \
      -o "$BUILD_DIR/tb_$uname.out" "${SRCS[@]}" > "$BUILD_DIR/tb_$uname.build.log" 2>&1; then
    grep -v "Extra digits" "$BUILD_DIR/tb_$uname.build.log"
    echo "build failed: $uname"; exit 1
  fi
done

CONFIGS=()
for u in "${UCODES[@]}"; do
  read -r uname _ <<<"$u"
  for t in "${TRAFFIC[@]}"; do
    read -r tname targs <<<"$t"
    CONFIGS+=("${uname}_${tname} $uname $targs")
  done
done

if [[ -n "${1:-}" ]]; then
  sel=()
  for cfg in "${CONFIGS[@]}"; do [[ "${cfg%% *}" =~ $1 ]] && sel+=("$cfg"); done
  CONFIGS=("${sel[@]}")
fi

EXTRA=""
[[ -n "${VCD:-}" ]] && EXTRA="+vcd"

run_one() {
  local name=$1 uname=$2; shift 2
  (cd "$BUILD_DIR" && vvp -n "tb_$uname.out" "$@" $EXTRA) > "$BUILD_DIR/$name.log" 2>&1 || true
  if tail -n 2 "$BUILD_DIR/$name.log" | grep -q '^PASS'; then
    printf '%-20s PASS\n' "$name"
  else
    printf '%-20s FAIL  (see %s)\n' "$name" "$BUILD_DIR/$name.log"
    grep -E 'ERROR' "$BUILD_DIR/$name.log" | head -4 | sed 's/^/    /'
  fi
}
export -f run_one
export BUILD_DIR EXTRA

results=$(printf '%s\n' "${CONFIGS[@]}" | xargs -P "$JOBS" -L1 bash -c 'run_one "$@"' _)
echo "$results" | sort
pass=$(grep -c ' PASS$' <<<"$results" || true)
fail=$(grep -c ' FAIL ' <<<"$results" || true)
echo "----"
echo "passed: $pass  failed: $fail"
(( fail == 0 ))
