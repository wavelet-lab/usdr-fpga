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
#   -m           also write the gold and master flash images of each board
#                (see below).
#   -M           write only the flash images, from the routed designs the
#                projects already hold: no project is created or built.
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
#   <board>_timing_summary.rpt    final timing summary (routed, or after
#                                 post-route phys_opt if the strategy runs it)
#   result.txt                    run status and timing numbers
#
# With -m or -M the script also writes the multiboot flash images of each
# board to DIR/images/:
#
#   <image name>_<fpga>_gold.bin    gold (fallback) image, flash address 0
#   <image name>_<fpga>_master.bin  master (operational) image
#
# for example usdr_r3_35T_gold.bin; boards.sh sets the image name and FPGA
# type of each board. Both images come from the board's routed checkpoint:
# write_images.tcl applies hw/<family>/<boot xdc>_gold.xdc or _master.xdc to
# it and runs only write_bitstream, so the design is not synthesized or
# implemented again and both images hold the same logic. The matching .bit
# files stay in DIR/<board>/.
#
# Vivado logs go to DIR/logs/, and a summary table to DIR/summary.txt.
# A board's status is OK (bitstream written, timing met), TIMING (bitstream
# written, timing not met: WNS, WHS or TPWS below zero) or FAIL (no
# bitstream, or a requested flash image was not written). With -M the timing
# numbers are those of the last build_all.sh build, if DIR still holds them.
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
images=0        # write the flash images
build=1         # create and build the projects
OUT_DIR="$REPO_DIR/out"
while getopts "fp:j:mMo:lh" opt; do
    case $opt in
        f) force=1 ;;
        m) images=1 ;;
        M) images=1; build=0 ;;
        p) par=$OPTARG ;;
        j) jobs=$OPTARG ;;
        o) OUT_DIR=$OPTARG ;;
        l) list_boards; exit 0 ;;
        h) usage; exit 0 ;;
        *) usage >&2; exit 2 ;;
    esac
done
shift $((OPTIND - 1))
if [ "$build" = 0 ] && [ "$force" = 1 ]; then
    echo "error: -f recreates and rebuilds the projects, -M does not build" >&2
    exit 2
fi
[ -n "$jobs" ] || jobs=$(( $(nproc) / par ))
[ "$jobs" -ge 1 ] || jobs=1

sel=$(select_boards "$@") || exit 2
mapfile -t boards <<<"$sel"

setup_vivado || exit 1
mkdir -p "$OUT_DIR/logs" || exit 1
OUT_DIR=$(cd "$OUT_DIR" && pwd)
IMG_DIR="$OUT_DIR/images"
if [ "$images" = 1 ]; then
    mkdir -p "$IMG_DIR" || exit 1
fi

trap 'trap - INT TERM; echo "interrupted" >&2; kill 0' INT TERM

# result_get <file> <key>: value of "key=value" in a result file.
result_get() { sed -n "s/^$2=//p" "$1" 2>/dev/null | head -n 1; }

# write_board_images <entry>: write the board's flash images from its routed
# checkpoint and copy the .bin files to IMG_DIR. Prints the variants written,
# e.g. "gold,master". Returns non-zero unless every variant was written.
write_board_images() {
    local e=$1 name fam stem image bdir log res dcp v xdc rc=0 done=""
    local -a args=()
    name=$(board_field "$e" 0)
    fam=$(board_field "$e" 1)
    stem=$(board_field "$e" 6)
    image=$(board_image "$e")
    bdir="$OUT_DIR/$name"
    log="$OUT_DIR/logs/images_$name.log"
    res="$bdir/images.txt"

    rm -f -- "$res" "$bdir/${image}"_*.bit "$bdir/${image}"_*.bin
    if ! dcp=$(board_routed_dcp "$e"); then
        echo "[$name] no routed checkpoint, build the project first" >&2
        return 1
    fi
    for v in "${IMAGE_VARIANTS[@]}"; do
        xdc="$HW_DIR/$fam/${stem}_$v.xdc"
        if [ ! -f "$xdc" ]; then
            echo "[$name] missing ${xdc#$REPO_DIR/}" >&2
            return 1
        fi
        args+=("$v=$xdc")
    done

    echo "[$name] writing ${IMAGE_VARIANTS[*]} images (log: ${log#$REPO_DIR/})" >&2
    (cd "$bdir" &&
     vivado -mode batch -nojournal -log "$log" \
            -source "$SCRIPTS_DIR/write_images.tcl" \
            -tclargs "$dcp" "$bdir/$image" "$res" "${args[@]}") >/dev/null 2>&1

    for v in "${IMAGE_VARIANTS[@]}"; do
        case "$(result_get "$res" "$v")" in
            OK*) cp -- "$bdir/${image}_$v.bin" "$IMG_DIR/" && done+="${done:+,}$v" || rc=1 ;;
            *)   echo "[$name] $v image FAILED: $(result_get "$res" "$v")" >&2; rc=1 ;;
        esac
    done
    echo "$done"
    return $rc
}

build_one() {
    local e=$1 name xpr bdir log res t0 dt status idir f wns whs tpws
    local built=0 imgs="" img_ok=1
    name=$(board_field "$e" 0)
    xpr=$(board_xpr "$e")
    bdir="$OUT_DIR/$name"
    log="$OUT_DIR/logs/build_$name.log"
    res="$bdir/result.txt"
    t0=$(date +%s)

    # Never leave images of an earlier build behind.
    [ "$images" = 1 ] && rm -f -- "$IMG_DIR/$(board_image "$e")"_*.bin

    if [ "$build" = 1 ]; then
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
        # A strategy with a post-route phys_opt step writes a second, final
        # report; it is the later one in this list and wins.
        for f in "$idir"/*_timing_summary_routed.rpt \
                 "$idir"/*_timing_summary_postroute_physopted.rpt; do
            [ -f "$f" ] && cp -- "$f" "$bdir/${name}_timing_summary.rpt"
        done
        [ -f "$bdir/$name.bit" ] && built=1
    else
        mkdir -p "$bdir"
        board_routed_dcp "$e" >/dev/null && built=1
    fi

    if [ "$images" = 1 ] && [ "$built" = 1 ]; then
        imgs=$(write_board_images "$e") || img_ok=0
    elif [ "$images" = 1 ]; then
        [ "$build" = 0 ] && echo "[$name] no routed checkpoint, build the project first" >&2
        img_ok=0
    fi

    wns=$(result_get "$res" wns)
    whs=$(result_get "$res" whs)
    tpws=$(result_get "$res" tpws)
    if [ "$built" = 0 ] || [ "$img_ok" = 0 ]; then
        status=FAIL
    elif [ "$build" = 0 ] && [ -z "$wns" ]; then
        status=OK       # images only, no timing numbers on record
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
        echo "images=$imgs"
    } >"$bdir/status"
    echo "[$name] $status  WNS=${wns:-?} WHS=${whs:-?} TPWS=${tpws:-?}${imgs:+  images: $imgs}"
    [ "$status" != FAIL ]
}

run_pool "$par" build_one "${boards[@]}"

# Summary table.
{
    printf '%-14s %-7s %9s %9s %9s %9s %7s  %-11s  %s\n' \
        board status WNS TNS WHS TPWS time images strategy
    for e in "${boards[@]}"; do
        name=$(board_field "$e" 0)
        res="$OUT_DIR/$name/result.txt"
        st="$OUT_DIR/$name/status"
        imgs=$(result_get "$st" images)
        printf '%-14s %-7s %9s %9s %9s %9s %7s  %-11s  %s\n' "$name" \
            "$(result_get "$st" status)" \
            "$(result_get "$res" wns)" "$(result_get "$res" tns)" \
            "$(result_get "$res" whs)" "$(result_get "$res" tpws)" \
            "$(result_get "$st" time)" "${imgs:--}" "$(result_get "$res" strategy)"
    done
} | tee "$OUT_DIR/summary.txt"
[ "$images" = 1 ] && echo "flash images: $IMG_DIR"

if grep -qE '^[^ ]+ +FAIL' "$OUT_DIR/summary.txt"; then
    exit 1
elif grep -qE '^[^ ]+ +TIMING' "$OUT_DIR/summary.txt"; then
    exit 3
fi
exit 0
