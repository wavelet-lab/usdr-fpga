# SPDX-License-Identifier: CERN-OHL-P
#
# Build one Vivado project to a bitstream. Called by build_all.sh:
#
#   vivado -mode batch -source build_project.tcl -tclargs <xpr> <jobs> <result file>
#
# Resets synth_1 (and with it impl_1), runs synthesis and implementation up to
# write_bitstream, and writes the run status and timing to <result file> as
# "key=value" lines.

lassign $argv xpr jobs result_file

open_project $xpr
# IP out-of-context runs are kept when complete. Reset the others: a run that
# was interrupted would otherwise look like it is still running.
foreach r [get_runs -quiet -filter {IS_SYNTHESIS && NAME != synth_1}] {
    if {[get_property PROGRESS $r] ne "100%"} {
        reset_run $r
    }
}
reset_run synth_1
launch_runs impl_1 -to_step write_bitstream -jobs $jobs
wait_on_run impl_1

set synth [get_runs synth_1]
set impl  [get_runs impl_1]
set fh [open $result_file w]
puts $fh "synth_status=[get_property STATUS $synth]"
puts $fh "synth_progress=[get_property PROGRESS $synth]"
puts $fh "impl_status=[get_property STATUS $impl]"
puts $fh "impl_progress=[get_property PROGRESS $impl]"
puts $fh "impl_dir=[get_property DIRECTORY $impl]"
puts $fh "strategy=[get_property STRATEGY $impl]"
foreach s {WNS TNS WHS THS TPWS} {
    puts $fh "[string tolower $s]=[get_property STATS.$s $impl]"
}
close $fh
close_project
