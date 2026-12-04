#!/usr/bin/env bash
# SPDX-License-Identifier: CERN-OHL-P
#
# Build the bitstreams of all known boards (see boards.sh).
#
# Usage: scripts/build_all.sh [options] [board regex...]
#
#   board regex  build only the boards whose name matches one of the
#                regular expressions, e.g. 'usdr_.*' or 'xtrx.*' ssdr_r3.
#                Default: all boards.
#   -f           delete and recreate every selected project before the build.
#                Default: create only the projects that do not exist yet.
#   -p N         build up to N boards at once (default 1). Each build needs
#                several GB of memory.
#   -j N         Vivado jobs per build (default: CPU count / -p).
#   -o DIR       output directory (default: out/).
#   -l           list the known boards and exit.
#   -h           show this help.
#
# For each board the script creates the project if needed (as
# create_projects.sh does), resets synth_1, and runs synthesis and
# implementation up to write_bitstream. It then copies the results to
# DIR/<board>/:
#
#   <board>.bit                   bitstream for JTAG programming
#   <board>.bin                   SPI flash image
#   <board>_timing_summary.rpt    routed timing summary
#   result.txt                    run status and timing numbers
#
# Vivado logs go to DIR/logs/, and a summary table to DIR/summary.txt.
# A board's status is OK (bitstream written, timing met), TIMING (bitstream
# written, timing not met: WNS, WHS or TPWS below zero) or FAIL (no
# bitstream).
#
# vivado must be on PATH, or VIVADO_SETTINGS must point to its settings64.sh
# (default /tools/Xilinx/2025.1/Vivado/settings64.sh).
#
# Exit status: 0 if every board is OK, 1 if any board FAILed, 3 if all
# bitstreams were written but some board did not meet timing, 2 on a usage
# error.

set -u
. "$(dirname "$0")/boards.sh"

usage() { sed -n '4,/^$/s/^# \{0,1\}//p' "$0"; }

force=0
par=1
jobs=""
OUT_DIR="$REPO_DIR/out"
while getopts "fp:j:o:lh" opt; do
    case $opt in
        f) force=1 ;;
        p) par=$OPTARG ;;
        j) jobs=$OPTARG ;;
        o) OUT_DIR=$OPTARG ;;
        l) list_boards; exit 0 ;;
        h) usage; exit 0 ;;
        *) usage >&2; exit 2 ;;
    esac
done
shift $((OPTIND - 1))
[ -n "$jobs" ] || jobs=$(( $(nproc) / par ))
[ "$jobs" -ge 1 ] || jobs=1

sel=$(select_boards "$@") || exit 2
mapfile -t boards <<<"$sel"

setup_vivado || exit 1
mkdir -p "$OUT_DIR/logs" || exit 1
OUT_DIR=$(cd "$OUT_DIR" && pwd)

trap 'trap - INT TERM; echo "interrupted" >&2; kill 0' INT TERM

# result_get <file> <key>: value of "key=value" in a result file.
result_get() { sed -n "s/^$2=//p" "$1" 2>/dev/null | head -n 1; }

build_one() {
    local e=$1 name xpr bdir log res t0 dt status idir f wns whs tpws
    name=$(board_field "$e" 0)
    xpr=$(board_xpr "$e")
    bdir="$OUT_DIR/$name"
    log="$OUT_DIR/logs/build_$name.log"
    res="$bdir/result.txt"
    t0=$(date +%s)

    rm -rf -- "$bdir"
    mkdir -p "$bdir"
    echo "status=FAIL" >"$bdir/status"

    if [ "$force" = 1 ] || [ ! -f "$xpr" ]; then
        create_board "$e" "$OUT_DIR/logs" "$force" || return 1
    fi

    echo "[$name] building with $jobs jobs (log: ${log#$REPO_DIR/})"
    # Run from the board's output directory so Vivado's scratch files land
    # there and parallel builds do not share a working directory.
    (cd "$bdir" &&
     vivado -mode batch -nojournal -log "$log" \
            -source "$SCRIPTS_DIR/build_project.tcl" \
            -tclargs "$xpr" "$jobs" "$res") >/dev/null 2>&1

    idir=$(result_get "$res" impl_dir)
    for f in "$idir"/*.bit "$idir"/*.bin; do
        [ -f "$f" ] && cp -- "$f" "$bdir/$name.${f##*.}"
    done
    for f in "$idir"/*_timing_summary_routed.rpt; do
        [ -f "$f" ] && cp -- "$f" "$bdir/${name}_timing_summary.rpt"
    done

    wns=$(result_get "$res" wns)
    whs=$(result_get "$res" whs)
    tpws=$(result_get "$res" tpws)
    if [ ! -f "$bdir/$name.bit" ]; then
        status=FAIL
    elif awk -v a="$wns" -v b="$whs" -v c="$tpws" \
             'BEGIN { exit !(a != "" && b != "" && a >= 0 && b >= 0 && (c == "" || c >= 0)) }'; then
        status=OK
    else
        status=TIMING
    fi
    dt=$(( $(date +%s) - t0 ))
    {
        echo "status=$status"
        echo "time=$(printf '%d:%02d' $((dt / 3600)) $((dt % 3600 / 60)))"
    } >"$bdir/status"
    echo "[$name] $status  WNS=${wns:-?} WHS=${whs:-?} TPWS=${tpws:-?}"
    [ "$status" != FAIL ]
}

run_pool "$par" build_one "${boards[@]}"

# Summary table.
{
    printf '%-14s %-7s %9s %9s %9s %9s %7s  %s\n' \
        board status WNS TNS WHS TPWS time strategy
    for e in "${boards[@]}"; do
        name=$(board_field "$e" 0)
        res="$OUT_DIR/$name/result.txt"
        st="$OUT_DIR/$name/status"
        printf '%-14s %-7s %9s %9s %9s %9s %7s  %s\n' "$name" \
            "$(result_get "$st" status)" \
            "$(result_get "$res" wns)" "$(result_get "$res" tns)" \
            "$(result_get "$res" whs)" "$(result_get "$res" tpws)" \
            "$(result_get "$st" time)" "$(result_get "$res" strategy)"
    done
} | tee "$OUT_DIR/summary.txt"

if grep -qE '^[^ ]+ +FAIL' "$OUT_DIR/summary.txt"; then
    exit 1
elif grep -qE '^[^ ]+ +TIMING' "$OUT_DIR/summary.txt"; then
    exit 3
fi
exit 0
