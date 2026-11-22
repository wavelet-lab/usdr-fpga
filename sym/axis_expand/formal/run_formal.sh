#!/usr/bin/env bash
# Run SymbiYosys on axis_expand. Requires sby, yosys, bitwuzla, yosys-abc in PATH
# (e.g. OSS CAD Suite).
#
#   ./run_formal.sh            # all tasks (sequential)
#   ./run_formal.sh prove_f3_w4 cover_f3_w2
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")"
exec sby -f axis_expand.sby "$@"
