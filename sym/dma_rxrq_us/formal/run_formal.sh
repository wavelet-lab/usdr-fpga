#!/usr/bin/env bash
# Run SymbiYosys on dma_rxrq_us. Requires sby, yosys, yosys-abc, bitwuzla,
# yices, rIC3 in PATH (OSS CAD Suite; /tools/oss-cad-suite is used if found).
#
#   ./run_formal.sh                  # default set, expected to pass
#   ./run_formal.sh bugs             # usage limits + RTL bug 3, expected to FAIL
#   ./run_formal.sh proofs           # refinement-map proofs (H and groups)
#   ./run_formal.sh bmc_db4 cover_b32
#   JOBS=4 TIMEOUT=14400 ./run_formal.sh
set -uo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")"
if ! command -v sby > /dev/null && [[ -x /tools/oss-cad-suite/bin/sby ]]; then
  export PATH=/tools/oss-cad-suite/bin:$PATH
fi

all_tasks() { awk '/^\[tasks\]/{f=1;next} /^\[/{f=0} f && NF && $1 !~ /^#/ {print $1}' dma_rxrq_us.sby; }
case "${1:-}" in
  "")     mapfile -t tasks < <(all_tasks | grep -E '^(bmc_|bmc[cd]_|cover_|prove_db4_a$)') ;;
  bugs)   mapfile -t tasks < <(all_tasks | grep -E '^bug') ;;
  proofs) mapfile -t tasks < <(all_tasks | grep -E '^(prove_db4_h|kind_db4_h)') ;;
  *)      tasks=("$@") ;;
esac
# rIC3 prove tasks use a ~17 process portfolio each: keep JOBS small
jobs=${JOBS:-6}
export timeout_s=${TIMEOUT:-14400}

run_one() {
  local t=$1 s; s=$(date +%s)
  sleep "$(( RANDOM % 3 ))"   # stagger: sby status database start-up race
  local res try
  for try in 1 2 3; do
    timeout "$timeout_s" sby -f dma_rxrq_us.sby "$t" > /dev/null 2>&1
    res=$(grep -ho 'DONE (.*' "dma_rxrq_us_$t/logfile.txt" 2>/dev/null || true)
    [[ -n "$res" || $(( $(date +%s) - s )) -ge "$timeout_s" ]] && break
    sleep "$(( 1 + RANDOM % 4 ))"
  done
  [[ -z "$res" ]] && res="NO RESULT (timeout ${timeout_s}s?)"
  local why
  why=$(grep -ho 'failed assertion .* at [^ ]*' "dma_rxrq_us_$t/logfile.txt" 2>/dev/null | head -1 | sed 's/.* at //')
  printf '%-16s %-22s %6ss  %s\n' "$t" "$res" "$(( $(date +%s) - s ))" "$why"
}
export -f run_one

log=$(mktemp run_formal.XXXXXX.log)
printf '%s\n' "${tasks[@]}" | xargs -P "$jobs" -I{} bash -c 'run_one {}' | tee "$log"
# bug* tasks are expected to FAIL, all others to PASS
n=$(awk '($1 ~ /^bug/ && /DONE \(FAIL/) || ($1 !~ /^bug/ && /DONE \(PASS/)' "$log" | wc -l)
mv -f "$log" run_formal.log
echo "----"
echo "as expected (bug*: FAIL, others: PASS): $n / ${#tasks[@]}"
(( n == ${#tasks[@]} ))
