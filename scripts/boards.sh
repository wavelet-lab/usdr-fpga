# SPDX-License-Identifier: CERN-OHL-P
#
# Board list and helpers shared by create_projects.sh and build_all.sh.
# Source this file; do not run it.
#
# Each BOARDS entry is "<name>:<family dir>:<project script>:<project dir>".
#   name           short board name used on the command line and for outputs
#   family dir     directory under hw/ that holds the project script
#   project script Tcl script that creates the Vivado project
#   project dir    directory the script creates, relative to the family dir;
#                  the project file is <project dir>/<project dir>.xpr
#
# To add a board, add its project script to hw/<family>/ and a line here.

BOARDS=(
    "usdr_35t:usdr:usdr_top_35t.tcl:usdr_35t"              # uSDR rev3/rev4
    "usdr_50t:usdr:usdr_top_50t.tcl:usdr_50t"              # uSDR PRO rev3/rev4
    "usdr_r2:usdr:usdr_top_r2.tcl:usdr_r2"                 # uSDR rev2
    "ssdr_r1:xsdr:ssdr_r1.tcl:ssdr_r1_top"                 # sSDR rev2, rev2.5
    "ssdr_r3:xsdr:ssdr_r3.tcl:ssdr_r3_top"                 # sSDR rev3
    "xsdr_r3:xsdr:xsdr_r3.tcl:xsdr_r3_top"                 # xSDR
    "xtrx_r45_35t:xsdr:xtrx_r45_35t.tcl:xtrx_r45_35t_top"  # XTRX r4 CS
    "xtrx_r45_50t:xsdr:xtrx_r45_50t.tcl:xtrx_r45_50t_top"  # XTRX r4/r5 PRO
)

SCRIPTS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_DIR="$(cd "$SCRIPTS_DIR/.." && pwd)"
HW_DIR="$REPO_DIR/hw"

# Default Vivado settings script, used when vivado is not on PATH.
VIVADO_SETTINGS="${VIVADO_SETTINGS:-/tools/Xilinx/2025.1/Vivado/settings64.sh}"
VIVADO_VERSION="2025.1"

# board_field <entry> <index>: field 0..3 of a BOARDS entry.
board_field() {
    local IFS=:
    local f=($1)
    echo "${f[$2]}"
}

# board_xpr <entry>: absolute path of the board's project file.
board_xpr() {
    local fam prj
    fam=$(board_field "$1" 1)
    prj=$(board_field "$1" 3)
    echo "$HW_DIR/$fam/$prj/$prj.xpr"
}

# select_boards <regex...>: print the BOARDS entries whose name matches any
# of the regular expressions (anchored), or all entries when none are given.
# Fails if a regex matches no board.
select_boards() {
    local e re n hit
    local -A seen=()
    if [ $# -eq 0 ]; then
        printf '%s\n' "${BOARDS[@]}"
        return 0
    fi
    for re in "$@"; do
        hit=0
        for e in "${BOARDS[@]}"; do
            n=$(board_field "$e" 0)
            if [[ $n =~ ^($re)$ ]]; then
                hit=1
                [ -n "${seen[$n]:-}" ] && continue
                seen[$n]=1
                printf '%s\n' "$e"
            fi
        done
        if [ $hit -eq 0 ]; then
            echo "error: no board matches '$re'" >&2
            list_boards >&2
            return 1
        fi
    done
}

list_boards() {
    local e
    echo "known boards:"
    for e in "${BOARDS[@]}"; do
        echo "  $(board_field "$e" 0)"
    done
}

# setup_vivado: make sure vivado is on PATH; warn on a version mismatch.
setup_vivado() {
    if ! command -v vivado >/dev/null 2>&1; then
        if [ -f "$VIVADO_SETTINGS" ]; then
            # shellcheck disable=SC1090
            . "$VIVADO_SETTINGS"
        fi
    fi
    if ! command -v vivado >/dev/null 2>&1; then
        echo "error: vivado not found. Put it on PATH or set VIVADO_SETTINGS" \
             "to its settings64.sh." >&2
        return 1
    fi
    local v
    v=$(vivado -version 2>/dev/null | awk 'NR==1 {print $2}')
    case "$v" in
        v$VIVADO_VERSION*) ;;
        *) echo "warning: Vivado $v found, the IP cores need $VIVADO_VERSION" >&2 ;;
    esac
}

# create_board <entry> <log dir> <force>: create the board's Vivado project
# with its project script. An existing project is kept unless force is 1, in
# which case its directory is deleted first. Returns non-zero on failure.
create_board() {
    local e=$1 logdir=$2 force=$3
    local name fam tcl prj dir xpr log
    name=$(board_field "$e" 0)
    fam=$(board_field "$e" 1)
    tcl=$(board_field "$e" 2)
    prj=$(board_field "$e" 3)
    dir="$HW_DIR/$fam/$prj"
    xpr="$dir/$prj.xpr"
    log="$logdir/create_$name.log"

    if [ -e "$dir" ]; then
        if [ "$force" != 1 ]; then
            echo "[$name] project exists, kept: ${dir#$REPO_DIR/}"
            return 0
        fi
        echo "[$name] deleting ${dir#$REPO_DIR/}"
        rm -rf -- "$dir"
    fi

    echo "[$name] creating project (log: ${log#$REPO_DIR/})"
    # The project scripts use paths relative to their own directory.
    if ! (cd "$HW_DIR/$fam" &&
          vivado -mode batch -nojournal -log "$log" -source "./$tcl") \
          >/dev/null 2>&1 || [ ! -f "$xpr" ]; then
        echo "[$name] FAILED to create project, see ${log#$REPO_DIR/}" >&2
        return 1
    fi
    echo "[$name] created ${xpr#$REPO_DIR/}"
}

# run_pool <max jobs> <function> <args...>: call <function> on each argument,
# with at most <max jobs> calls running at once. Returns non-zero if any call
# failed.
run_pool() {
    local max=$1 fn=$2 a pid rc=0
    local -a pids=()
    shift 2
    for a in "$@"; do
        while [ "$(jobs -rp | wc -l)" -ge "$max" ]; do
            wait -n 2>/dev/null || true
        done
        "$fn" "$a" &
        pids+=($!)
    done
    for pid in "${pids[@]}"; do
        wait "$pid" || rc=1
    done
    return $rc
}
