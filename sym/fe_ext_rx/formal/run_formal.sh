#!/usr/bin/env bash
# Run SymbiYosys on the complete fe_ext_rx RX path. Requires sby, yosys,
# bitwuzla, yosys-abc in PATH (e.g. OSS CAD Suite).
#
#   ./run_formal.sh                       # all tasks, 8 in parallel
#   ./run_formal.sh prove_ch8_12 data_ch8_3x16
#   JOBS=4 ./run_formal.sh
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")"
exec sby -j "${JOBS:-8}" -f fe_ext_rx.sby "$@"
