# Vivado hardware-manager back end for pcie_diag.py.
#
# Run as: vivado -mode batch -nolog -nojournal -notrace -source vivado_axi.tcl
# Reads one command per line from stdin and answers with a single line:
#   "@@OK <result>" or "@@ERR <message>".
# Only AXI reads are issued: the PCIe debugger is read-only.

# Open the target and pick the first device matching dev_filter that has a
# JTAG-to-AXI core (other devices in the chain, e.g. a Zynq ARM DAP, a CPLD
# or a second FPGA without the debugger, are skipped).
proc open_target {url hw_target dev_filter} {
    open_hw_manager
    if {$url eq ""} { connect_hw_server -allow_non_jtag } else {
        connect_hw_server -url $url -allow_non_jtag
    }
    if {$hw_target eq ""} { open_hw_target } else {
        set t [get_hw_targets $hw_target]
        if {[llength $t] == 0} {
            error "no hw_target matching $hw_target (have [join [get_hw_targets] {, }])"
        }
        open_hw_target [lindex $t 0]
    }
    set devs [get_hw_devices $dev_filter]
    if {[llength $devs] == 0} {
        error "no hw_device matching $dev_filter (chain: [join [get_hw_devices] {, }])"
    }
    set chain [join [get_hw_devices] ,]
    set first ""
    foreach d $devs {
        current_hw_device $d
        # No probes file: JTAG-to-AXI cores are found without one.
        if {[catch {refresh_hw_device -update_hw_probes false $d}]} { continue }
        if {$first eq ""} { set first $d }
        set axis [get_hw_axis -quiet -of_objects $d]
        if {[llength $axis] > 0} {
            return "device=$d part=[get_property PART $d] target=[current_hw_target] chain=$chain axis=[join $axis ,]"
        }
    }
    if {$first eq ""} { error "no device matching $dev_filter could be refreshed (chain: $chain)" }
    current_hw_device $first
    return "device=$first part=[get_property PART $first] target=[current_hw_target] chain=$chain axis="
}

# Read a list of 32-bit words, one AXI4-Lite read each (the core's read
# queue length is 1).  Stops at the first failing read:
#   result = "<n_ok> <ms> <w0> <w1> ..." on success,
#   error  = "after <n_ok> reads: <message>" on failure.
proc axi_rd {axi addrs} {
    set t [create_hw_axi_txn -force diag_rd [get_hw_axis $axi] \
               -address 00000000 -type read -len 1]
    set out {}
    set t0 [clock milliseconds]
    foreach a $addrs {
        set_property CMD.ADDR [format %08X $a] $t
        if {[catch {run_hw_axi $t} msg]} {
            catch {reset_hw_axi [get_hw_axis $axi]}
            error "after [llength $out] reads at [format 0x%05X $a]: $msg"
        }
        lappend out [get_property DATA $t]
    }
    return "[llength $out] [expr {[clock milliseconds] - $t0}] [join $out { }]"
}

proc close_target {} {
    catch {close_hw_target}
    catch {disconnect_hw_server}
    return ""
}

fconfigure stdout -buffering line
puts "@@READY"
while {[gets stdin line] >= 0} {
    if {[string trim $line] eq ""} { continue }
    if {[catch {uplevel #0 $line} res]} {
        puts "@@ERR [string map {"\n" " | "} $res]"
    } else {
        puts "@@OK [string map {"\n" " | "} $res]"
    }
    flush stdout
}
