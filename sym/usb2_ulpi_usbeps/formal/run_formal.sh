#!/usr/bin/env bash
# SPDX-License-Identifier: CERN-OHL-P
#
# Copyright 2026 Wavelet Lab
#
# USDR PROJECT
#
# Run SymbiYosys on usb2_ulpi_usbeps (system level). Requires sby, yosys,
# yices, abc in PATH (/tools/oss-cad-suite is used if found) and dut_init.il
# (./gen_init.sh, rerun after an RTL change).
#
#   ./run_formal.sh                    # default task set, parallel
#   ./run_formal.sh bmc_125 cover_125
#   JOBS=2 TIMEOUT=7200 ./run_formal.sh
set -uo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")"
if ! command -v sby > /dev/null && [[ -x /tools/oss-cad-suite/bin/sby ]]; then
  export PATH=/tools/oss-cad-suite/bin:$PATH
fi
[[ -f dut_init.il ]] || { echo "dut_init.il missing: run ./gen_init.sh"; exit 1; }

if (( $# )); then
  tasks=("$@")
else
  mapfile -t tasks < <(awk '/^\[tasks\]/{f=1;next} /^\[/{f=0} f && NF && !/^#/ {print $1}' usb2_ulpi_usbeps.sby)
fi
jobs=${JOBS:-6}
export timeout_s=${TIMEOUT:-14400}

run_one() {
  local t=$1 s; s=$(date +%s)
  sleep "$(( RANDOM % 3 ))"   # stagger: sby status database start-up race
  local res try
  for try in 1 2 3; do
    timeout "$timeout_s" sby -f usb2_ulpi_usbeps.sby "$t" > /dev/null 2>&1
    res=$(grep -ho 'DONE (.*' "usb2_ulpi_usbeps_$t/logfile.txt" 2>/dev/null || true)
    [[ -n "$res" || $(( $(date +%s) - s )) -ge "$timeout_s" ]] && break
    sleep "$(( 1 + RANDOM % 4 ))"
  done
  [[ -z "$res" ]] && res="NO RESULT (timeout ${timeout_s}s?)"
  local why
  why=$(grep -ho 'failed assertion .* at [^ ]*\|Assert failed in [^ ]*' "usb2_ulpi_usbeps_$t/logfile.txt" 2>/dev/null | head -1 | sed 's/.* at //')
  printf '%-12s %-22s %6ss  %s\n' "$t" "$res" "$(( $(date +%s) - s ))" "$why"
}
export -f run_one

log=$(mktemp run_formal.XXXXXX.log)
printf '%s\n' "${tasks[@]}" | xargs -P "$jobs" -I{} bash -c 'run_one {}' | tee "$log"
pass=$(grep -c 'DONE (.*rc=0)' "$log" || true)
mv -f "$log" run_formal.log
echo "----"
echo "passed: $pass / ${#tasks[@]}"
(( pass == ${#tasks[@]} ))
