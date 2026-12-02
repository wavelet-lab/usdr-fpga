#!/usr/bin/env bash
# Run the reconf_dsp_fir multiplexing formal checks (fv_mux_addr, fv_mux_fb).
#   ./run_formal.sh                      # all tasks of both harnesses
#   ./run_formal.sh fv_mux_fb prove_e1_n4_s1_w36
#   JOBS=2 TIMEOUT=7200 ./run_formal.sh
set -uo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")"
if ! command -v sby > /dev/null && [[ -x /tools/oss-cad-suite/bin/sby ]]; then
  export PATH=/tools/oss-cad-suite/bin:$PATH
fi
list=()
if (( $# >= 2 )); then
  for t in "${@:2}"; do list+=("$1 $t"); done
else
  for h in ${1:-fv_mux_addr fv_mux_fb}; do
    while read -r t; do list+=("$h $t"); done < <(awk '/^\[tasks\]/{f=1;next} /^\[/{f=0} f && NF {print $1}' $h.sby)
  done
fi
jobs=${JOBS:-2}            # prove tasks (rIC3 portfolio) use ~17 processes each
export timeout_s=${TIMEOUT:-7200}
run_one() {
  local h=$1 t=$2 s res try; s=$(date +%s)
  sleep "$(( RANDOM % 5 ))"           # stagger: sby status database start-up race
  for try in 1 2 3; do
    timeout "$timeout_s" sby -f "$h.sby" "$t" > /dev/null 2>&1
    res=$(grep -ho 'DONE (.*' "${h}_$t/logfile.txt" 2>/dev/null || true)
    [[ -n "$res" || $(( $(date +%s) - s )) -ge "$timeout_s" ]] && break
    sleep "$(( 1 + RANDOM % 4 ))"
  done
  [[ -z "$res" ]] && res="NO RESULT (timeout ${timeout_s}s?)"
  local why; why=$(grep -ho 'failed assertion .* at [^ ]*' "${h}_$t/logfile.txt" 2>/dev/null | head -1 | sed 's/.* at //')
  printf '%-12s %-22s %-20s %6ss  %s\n' "$h" "$t" "$res" "$(( $(date +%s) - s ))" "$why"
}
export -f run_one
printf '%s\n' "${list[@]}" | xargs -P "$jobs" -L1 bash -c 'run_one "$@"' _
