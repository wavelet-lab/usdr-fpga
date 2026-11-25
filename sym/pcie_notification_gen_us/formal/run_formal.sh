#!/usr/bin/env bash
# Run SymbiYosys on pcie_notification_gen_us. Requires sby, yosys, yosys-abc,
# bitwuzla in PATH (e.g. OSS CAD Suite; /tools/oss-cad-suite is used if found).
#
#   ./run_formal.sh                        # default task set, parallel
#   ./run_formal.sh bmc_usp_128 cover_s7_64
#   JOBS=4 TIMEOUT=7200 ./run_formal.sh
set -uo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")"
if ! command -v sby > /dev/null && [[ -x /tools/oss-cad-suite/bin/sby ]]; then
  export PATH=/tools/oss-cad-suite/bin:$PATH
fi

if (( $# )); then
  tasks=("$@")
else
  # default: bmc, cover and the per-group proofs (A, B, C+D, E, F, H, and G
  # as *_live). All-at-once proofs (*_safe, prove_<mode>, *_b1) on request.
  mapfile -t tasks < <(awk '/^\[tasks\]/{f=1;next} /^\[/{f=0} f && NF {print $1}' pcie_notification_gen_us.sby |
                       grep -E '^(bmc_|cover_|prove_.*_(live|a|b|h|cd|e|f)$)')
fi
# rIC3 prove tasks use a ~17 process portfolio each: keep JOBS small
jobs=${JOBS:-4}
export timeout_s=${TIMEOUT:-7200}

run_one() {
  local t=$1 s; s=$(date +%s)
  sleep "$(( RANDOM % 3 ))"   # stagger: sby status database start-up race
  local res try
  for try in 1 2 3; do
    timeout "$timeout_s" sby -f pcie_notification_gen_us.sby "$t" > /dev/null 2>&1
    res=$(grep -ho 'DONE (.*' "pcie_notification_gen_us_$t/logfile.txt" 2>/dev/null || true)
    # no result after a short run: sby lost the status-database race when
    # several tasks start/finish together -> retry
    [[ -n "$res" || $(( $(date +%s) - s )) -ge "$timeout_s" ]] && break
    sleep "$(( 1 + RANDOM % 4 ))"
  done
  [[ -z "$res" ]] && res="NO RESULT (timeout ${timeout_s}s?)"
  local why
  why=$(grep -ho 'failed assertion .* at [^ ]*' "pcie_notification_gen_us_$t/logfile.txt" 2>/dev/null | head -1 | sed 's/.* at //')
  printf '%-15s %-22s %6ss  %s\n' "$t" "$res" "$(( $(date +%s) - s ))" "$why"
}
export -f run_one

# own log per invocation: concurrent runs must not truncate each other
log=$(mktemp run_formal.XXXXXX.log)
printf '%s\n' "${tasks[@]}" | xargs -P "$jobs" -I{} bash -c 'run_one {}' | tee "$log"
pass=$(grep -c 'DONE (PASS' "$log" || true)
mv -f "$log" run_formal.log
echo "----"
echo "passed: $pass / ${#tasks[@]}"
(( pass == ${#tasks[@]} ))
