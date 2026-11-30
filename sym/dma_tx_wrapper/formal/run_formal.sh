#!/usr/bin/env bash
# Run SymbiYosys on dma_tx_wrapper. Requires sby, yosys, yosys-abc, bitwuzla
# in PATH (OSS CAD Suite; /tools/oss-cad-suite is used if found).
#
#   ./run_formal.sh                  # default set, expected to pass
#   ./run_formal.sh issues           # known RTL issues, expected to FAIL
#   ./run_formal.sh bmc cover
#   JOBS=4 TIMEOUT=14400 ./run_formal.sh
#
# Run time: depth 50 is not reached in practice. abc bmc3 clears steps 0..44
# in 1.2-2 h (bmc_mrrs512 and bmc_tag32 are slower), but step 45 alone takes
# more than 4 h. A timeout then prints the deepest clean step. The shortest
# known bug trace (cplbuf double pop) is 45 steps, found in ~70 min.
set -uo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")"
if ! command -v sby > /dev/null && [[ -x /tools/oss-cad-suite/bin/sby ]]; then
  export PATH=/tools/oss-cad-suite/bin:$PATH
fi

all_tasks() { awk '/^\[tasks\]/{f=1;next} /^\[/{f=0} f && NF && $1 !~ /^#/ {print $1}' dma_tx_wrapper.sby; }
expect=PASS
case "${1:-}" in
  "")     mapfile -t tasks < <(all_tasks | grep -E '^(bmc|bmc_.*|cover|stop_idle|stop_any|stale_sweep|stale_stop|post_stopped)$') ;;
  issues) mapfile -t tasks < <(all_tasks | grep -E '^(descr_hold|early)$'); expect=FAIL ;;
  *)      tasks=("$@") ;;
esac
jobs=${JOBS:-6}
export timeout_s=${TIMEOUT:-14400}

run_one() {
  local t=$1 s; s=$(date +%s)
  sleep "$(( RANDOM % 3 ))"   # stagger: sby status database start-up race
  local res try
  for try in 1 2 3; do
    timeout "$timeout_s" sby -f dma_tx_wrapper.sby "$t" > /dev/null 2>&1
    res=$(grep -ho 'DONE (.*' "dma_tx_wrapper_$t/logfile.txt" 2>/dev/null || true)
    [[ -n "$res" || $(( $(date +%s) - s )) -ge "$timeout_s" ]] && break
    sleep "$(( 1 + RANDOM % 4 ))"
  done
  local why
  why=$(grep -ho 'failed assertion .* at [^ ]* step [0-9]*' "dma_tx_wrapper_$t/logfile.txt" 2>/dev/null | head -1 | sed 's/.* at //')
  if [[ -z "$res" ]]; then
    # abc bmc3 prints "N +" when frame N has no counterexample
    res="NO RESULT (timeout)"
    why="no CEX up to step $(grep -ho 'engine_0: *[0-9]* +' "dma_tx_wrapper_$t/logfile.txt" 2>/dev/null | tail -1 | tr -dc 0-9)"
  fi
  printf '%-14s %-22s %6ss  %s\n' "$t" "$res" "$(( $(date +%s) - s ))" "$why"
}
export -f run_one

log=$(mktemp run_formal.XXXXXX.log)
printf '%s\n' "${tasks[@]}" | xargs -P "$jobs" -I{} bash -c 'run_one {}' | tee "$log"
n=$(grep -c "DONE ($expect" "$log" || true)
mv -f "$log" run_formal.log
echo "----"
echo "$expect as expected: $n / ${#tasks[@]}"
(( n == ${#tasks[@]} ))
