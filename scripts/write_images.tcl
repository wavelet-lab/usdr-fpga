# SPDX-License-Identifier: CERN-OHL-P
#
# Write the multiboot flash images of one board from its routed checkpoint.
# Called by build_all.sh:
#
#   vivado -mode batch -source write_images.tcl -tclargs \
#       <routed dcp> <output prefix> <result file> <variant>=<xdc>...
#
# For each <variant>=<xdc> pair (for example gold=.../usdr_boot_gold.xdc) the
# script opens the checkpoint, clears the multiboot settings stored in it,
# applies the settings in <xdc> and writes <output prefix>_<variant>.bit and
# .bin. Only write_bitstream runs: the design is not synthesized, placed or
# routed again, so all images of a board hold the same logic and timing.
#
# The status of each image is written to <result file> as
# "<variant>=OK <bin size>" or "<variant>=FAIL <reason>".

set variants [lassign $argv dcp out_prefix result_file]

# Bitstream properties that differ between the images. They are reset before
# a variant file is applied, so an image depends only on its own file and not
# on the settings the project was implemented with.
set boot_props {
    BITSTREAM.CONFIG.NEXT_CONFIG_ADDR
    BITSTREAM.CONFIG.NEXT_CONFIG_REBOOT
    BITSTREAM.CONFIG.TIMER_CFG
    BITSTREAM.CONFIG.CONFIGFALLBACK
}

proc write_image {dcp xdc out boot_props} {
    open_checkpoint $dcp
    foreach p $boot_props {
        reset_property $p [current_design]
    }
    read_xdc -unmanaged $xdc
    foreach p $boot_props {
        puts "write_images: $p = [get_property $p [current_design]]"
    }
    write_bitstream -force -bin_file $out.bit
    set size [file size $out.bin]
    # The next image starts at NEXT_CONFIG_ADDR; this one must end before it.
    set next [get_property BITSTREAM.CONFIG.NEXT_CONFIG_ADDR [current_design]]
    # Vivado returns the address as 32'h001C0000 (empty when not set).
    if {[regexp -nocase {(?:'h|0x)([0-9a-f]+)$} $next -> hex]} {
        scan $hex %x next_addr
        if {$next_addr > 0 && $size > $next_addr} {
            error "$out.bin is $size bytes, over NEXT_CONFIG_ADDR $next"
        }
    }
    close_design
    return $size
}

set fh [open $result_file w]
set failed 0
foreach v $variants {
    lassign [split $v =] name xdc
    if {[catch {write_image $dcp $xdc ${out_prefix}_$name $boot_props} msg]} {
        puts "write_images: ERROR: $name: $msg"
        puts $fh "$name=FAIL [lindex [split $msg \n] 0]"
        set failed 1
        catch {close_design}
    } else {
        puts $fh "$name=OK $msg"
    }
    flush $fh
}
close $fh
exit $failed
