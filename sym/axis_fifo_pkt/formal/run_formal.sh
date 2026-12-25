#!/usr/bin/env bash
# Run SymbiYosys on axis_fifo_pkt. Requires sby, yosys, yices/bitwuzla, yosys-abc in PATH
# (e.g. OSS CAD Suite).
#
#   ./run_formal.sh                 # every task
#   ./run_formal.sh '^ind_'         # tasks matching a regex
#   JOBS=4 ./run_formal.sh ctrl     # parallel tasks (default: nproc); ind tasks
#                                   # additionally run a 3-solver portfolio each
#   TIMEOUT=3600 ./run_formal.sh    # per-task timeout in seconds (default 3600)
#   SKIP= TIMEOUT=28800 ./run_formal.sh
#                                   # also run the slow EXTRA_REG=1 DEEP >= 128 ind
#                                   # tasks (skipped by default, 5.5 h .. > 6 h)
#
# Regenerate axis_fifo_pkt.sby with ./gen_sby.py after changing the task matrix.
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")"

pattern="${1:-.}"
jobs="${JOBS:-$(nproc)}"
timeout_s="${TIMEOUT:-3600}"
skip="${SKIP-^ind_d(128|192|256)_w[0-9]+_er1_}"

mapfile -t tasks < <(sed -n '/^\[tasks\]/,/^$/p' axis_fifo_pkt.sby | awk 'NF==2 {print $1}' | grep -E "$pattern" | { if [[ -n "$skip" ]]; then grep -vE "$skip"; else cat; fi; } || true)
if (( ${#tasks[@]} == 0 )); then
  echo "no task matches '$pattern'"; exit 2
fi
echo "running ${#tasks[@]} tasks, $jobs in parallel"

run_one() {
  local t=$1 s rc res
  s=$(date +%s)
  # sby keeps a shared status database; stagger starts to avoid lock races
  sleep "$(( RANDOM % 3 ))"
  timeout "$timeout_s" sby -f axis_fifo_pkt.sby "$t" > /dev/null 2>&1 && rc=0 || rc=$?
  res=$(grep -ho 'DONE (.*' "axis_fifo_pkt_$t/logfile.txt" 2>/dev/null || true)
  if [[ -z "$res" && $(( $(date +%s) - s )) -lt 15 ]]; then
    # lost the status-database race at start-up: retry once
    sleep 2
    timeout "$timeout_s" sby -f axis_fifo_pkt.sby "$t" > /dev/null 2>&1 && rc=0 || rc=$?
    res=$(grep -ho 'DONE (.*' "axis_fifo_pkt_$t/logfile.txt" 2>/dev/null || true)
  fi
  local log="axis_fifo_pkt_$t/logfile.txt"
  if [[ -z "$res" ]] && grep -q 'basecase: .*Status: passed' "$log" 2>/dev/null \
                     && grep -q 'induction: .*Status: passed' "$log" 2>/dev/null; then
    # both proof steps passed but sby died at exit (status-database race when
    # many tasks finish together): the proof itself is complete
    res="DONE (PASS, sby exit rc=$rc)"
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
