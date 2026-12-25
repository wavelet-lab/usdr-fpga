#!/usr/bin/env bash
# Run SymbiYosys on axis_fifo. Requires sby, yosys, yices/bitwuzla, yosys-abc in PATH
# (e.g. OSS CAD Suite).
#
#   ./run_formal.sh                 # every task
#   ./run_formal.sh '^ind_'         # tasks matching a regex
#   JOBS=4 ./run_formal.sh ctrl     # parallel jobs (default: nproc / 2)
#   TIMEOUT=3600 ./run_formal.sh    # per-task timeout in seconds (default 3600)
#
# Regenerate axis_fifo.sby with ./gen_sby.py after changing the task matrix.
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")"

pattern="${1:-.}"
jobs="${JOBS:-$(( $(nproc) / 2 > 0 ? $(nproc) / 2 : 1 ))}"
timeout_s="${TIMEOUT:-3600}"

mapfile -t tasks < <(sed -n '/^\[tasks\]/,/^$/p' axis_fifo.sby | awk 'NF==2 {print $1}' | grep -E "$pattern" || true)
if (( ${#tasks[@]} == 0 )); then
  echo "no task matches '$pattern'"; exit 2
fi
echo "running ${#tasks[@]} tasks, $jobs in parallel"

run_one() {
  local t=$1 s rc res
  s=$(date +%s)
  # sby keeps a shared status database; stagger starts to avoid lock races
  sleep "$(( RANDOM % 3 ))"
  timeout "$timeout_s" sby -f axis_fifo.sby "$t" > /dev/null 2>&1 && rc=0 || rc=$?
  res=$(grep -ho 'DONE (.*' "axis_fifo_$t/logfile.txt" 2>/dev/null || true)
  if [[ -z "$res" && $(( $(date +%s) - s )) -lt 15 ]]; then
    # lost the status-database race at start-up: retry once
    sleep 2
    timeout "$timeout_s" sby -f axis_fifo.sby "$t" > /dev/null 2>&1 && rc=0 || rc=$?
    res=$(grep -ho 'DONE (.*' "axis_fifo_$t/logfile.txt" 2>/dev/null || true)
  fi
  [[ -z "$res" ]] && res="NO RESULT (rc=$rc, timeout ${timeout_s}s?)"
  printf '%-22s %-22s %5ss\n' "$t" "$res" "$(( $(date +%s) - s ))"
}
export -f run_one
export timeout_s

printf '%s\n' "${tasks[@]}" | xargs -P "$jobs" -I{} bash -c 'run_one {}' | tee run_formal.log

echo "----"
pass=$(grep -c 'DONE (PASS' run_formal.log || true)
echo "passed: $pass / ${#tasks[@]}"
(( pass == ${#tasks[@]} ))
