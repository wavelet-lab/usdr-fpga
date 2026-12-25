#!/usr/bin/env bash
# Run SymbiYosys on data_packer. Requires sby, yosys, bitwuzla, yosys-abc in PATH
# (e.g. OSS CAD Suite).
#
#   ./run_formal.sh                  # all tasks (sequential)
#   ./run_formal.sh prove_ch4_c3 cover_ch8_c3
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")"
exec sby -f data_packer.sby "$@"
