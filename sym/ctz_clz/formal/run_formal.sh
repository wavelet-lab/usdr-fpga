#!/usr/bin/env bash
# Run SymbiYosys on ctz_clz. Requires sby, yosys, bitwuzla in PATH
# (e.g. OSS CAD Suite).
#
#   ./run_formal.sh                       # all tasks (sequential)
#   ./run_formal.sh prove_w25_32 cover_w1_16
#
# bad_order is a negative test (expect fail): it PASSES when the solver finds
# a counterexample to the deliberately wrong priority direction.
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")"
exec sby -f ctz_clz.sby "$@"
