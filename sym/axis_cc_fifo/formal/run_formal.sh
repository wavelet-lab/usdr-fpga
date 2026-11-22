#!/usr/bin/env bash
# Run SymbiYosys on axis_cc_fifo. Requires sby + yosys + yices in PATH
# (e.g. from https://github.com/YosysHQ/oss-cad-suite-build).
#
#   ./run_formal.sh                    # all tasks
#   ./run_formal.sh bmc_default ...    # selected tasks
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")"
exec sby -f axis_cc_fifo.sby "$@"
