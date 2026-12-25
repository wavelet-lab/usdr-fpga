#!/usr/bin/env bash
# Run SymbiYosys on the complete fe_ext_tx2 TX path. Requires sby, yosys,
# yices, yosys-abc in PATH (e.g. OSS CAD Suite, /tools/oss-cad-suite/bin).
#
#   ./run_formal.sh                       # all tasks, 8 in parallel
#   ./run_formal.sh prove_ch8_12 data_ch16_3x16
#   JOBS=4 ./run_formal.sh
#
# bug_* tasks are expected to FAIL (known issues, see README.md); sby reports
# them as "DONE (FAIL, rc=0)" when the expected counterexample is found.
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")"
exec sby -j "${JOBS:-8}" -f fe_ext_tx2.sby "$@"
