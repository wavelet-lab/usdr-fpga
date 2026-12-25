#!/usr/bin/env bash
# Run SymbiYosys on axis_fifo_trd. Requires sby, yosys, yosys-abc and bitwuzla
# in PATH (e.g. OSS CAD Suite).
#
#   ./run_formal.sh               # all tasks
#   ./run_formal.sh prove_w4 live_w4
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")"
exec sby -f axis_fifo_trd.sby "$@"
