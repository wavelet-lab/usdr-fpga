#!/usr/bin/env bash
# Run SymbiYosys on data_expander. Requires sby, yosys, bitwuzla, yosys-abc in PATH
# (e.g. OSS CAD Suite).
#
#   ./run_formal.sh                       # all tasks (sequential)
#   ./run_formal.sh prove_ch4_dw16_s1 cover_ch4_dw3_s0
#
# bad_missing / bad_spurious are negative tests (expect fail): they PASS when
# the solver finds the counterexample showing the lookahead contract is needed.
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")"
exec sby -f data_expander.sby "$@"
