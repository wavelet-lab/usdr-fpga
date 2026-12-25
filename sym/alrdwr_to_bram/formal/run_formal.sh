#!/usr/bin/env bash
# Run SymbiYosys on alrdwr_to_bram. Requires sby, yosys, bitwuzla, yosys-abc in PATH
# (e.g. OSS CAD Suite).
#
#   ./run_formal.sh                          # all tasks (sequential)
#   ./run_formal.sh prove_s0_p0 cover_s2_p1
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")"
exec sby -f alrdwr_to_bram.sby "$@"
