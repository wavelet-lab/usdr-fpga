#!/usr/bin/env bash
# SPDX-License-Identifier: CERN-OHL-P
#
# Create the Vivado projects of all known boards (see boards.sh).
#
# Usage: scripts/create_projects.sh [options] [board regex...]
#
#   board regex  create only the boards whose name matches one of the
#                regular expressions, e.g. 'usdr_.*' or 'xtrx.*' ssdr_r3.
#                Default: all boards.
#   -f           delete and recreate projects that already exist.
#                Default: keep existing projects.
#   -p N         create up to N projects at once (default 1).
#   -o DIR       output directory; logs go to DIR/logs (default: out/).
#   -l           list the known boards and exit.
#   -h           show this help.
#
# Each project is created by its script in hw/<family>/, in the directory
# listed in boards.sh (for example hw/usdr/usdr_35t/usdr_35t.xpr). The scripts
# do not run synthesis or implementation; use build_all.sh for that.
#
# vivado must be on PATH, or VIVADO_SETTINGS must point to its settings64.sh
# (default /tools/Xilinx/2025.1/Vivado/settings64.sh).
#
# Exit status: 0 if every selected project exists at the end, 1 otherwise,
# 2 on a usage error.

set -u
. "$(dirname "$0")/boards.sh"

usage() { sed -n '4,/^$/s/^# \{0,1\}//p' "$0"; }

force=0
par=1
OUT_DIR="$REPO_DIR/out"
while getopts "fp:o:lh" opt; do
    case $opt in
        f) force=1 ;;
        p) par=$OPTARG ;;
        o) OUT_DIR=$OPTARG ;;
        l) list_boards; exit 0 ;;
        h) usage; exit 0 ;;
        *) usage >&2; exit 2 ;;
    esac
done
shift $((OPTIND - 1))

sel=$(select_boards "$@") || exit 2
mapfile -t boards <<<"$sel"

setup_vivado || exit 1
mkdir -p "$OUT_DIR/logs" || exit 1
OUT_DIR=$(cd "$OUT_DIR" && pwd)

trap 'trap - INT TERM; echo "interrupted" >&2; kill 0' INT TERM

create_one() { create_board "$1" "$OUT_DIR/logs" "$force"; }
run_pool "$par" create_one "${boards[@]}"
