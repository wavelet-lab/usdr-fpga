set origin_dir [file dirname [info script]]
set root_dir [file normalize "$origin_dir/../.."]
set lib_dir [file normalize "$root_dir/lib"]

# Variant wrappers (usdr_top_35t.tcl, usdr_top_50t.tcl, usdr_top_r2.tcl) set
# these before sourcing this file; the defaults keep standalone use working.
if {![info exists fpga_part]}    { set fpga_part    "xc7a35tcpg236-2" }
if {![info exists project_name]} { set project_name "usdr" }
if {![info exists project_dir]}  { set project_dir  "$origin_dir/usdr" }
if {![info exists usdr_defines]} { set usdr_defines { FE_TX_IPCORE=fe_ext_tx2 DEBUG_PCIE=1 } }
# Board pinout/bitstream constraints; usdr_impl.xdc is always added after it.
if {![info exists usdr_xdc]}     { set usdr_xdc     "usdr_ucf_r3.xdc" }
# Multiboot settings the project's own bitstream is written with:
# usdr_boot_gold.xdc or usdr_boot_master.xdc. scripts/build_all.sh -m writes
# both images from one routed design, whatever is selected here.
if {![info exists usdr_boot_xdc]} { set usdr_boot_xdc "usdr_boot_gold.xdc" }
# xfft_0 variant: ip/xfft_0_no_ramb/xfft_0.xci keeps the FFT out of block RAM
# so the design fits the xc7a35t BRAM budget; the 50t uses the stock core.
if {![info exists usdr_xfft_xci]} { set usdr_xfft_xci "ip/xfft_0/xfft_0.xci" }
# Implementation strategy for impl_1; empty keeps the Vivado default.
if {![info exists usdr_impl_strategy]} { set usdr_impl_strategy "" }

create_project $project_name $project_dir

set proj_dir [get_property directory [current_project]]
set obj [get_projects $project_name]
set_property "part" "$fpga_part" $obj
set_property "simulator_language" "Mixed" $obj
set_property "source_mgmt_mode" "DisplayOnly" $obj
set_property "target_language" "Verilog" $obj

if {[string equal [get_filesets -quiet sources_1] ""]} {
  create_fileset -srcset sources_1
}

set obj [get_filesets sources_1]
add_files -norecurse -fileset $obj $lib_dir/bus
add_files -norecurse -fileset $obj $lib_dir/cc
add_files -norecurse -fileset $obj $lib_dir/dma
add_files -norecurse -fileset $obj $lib_dir/dsp
add_files -norecurse -fileset $obj $lib_dir/dsp_fft
add_files -norecurse -fileset $obj $lib_dir/fe
add_files -norecurse -fileset $obj $lib_dir/gpio
add_files -norecurse -fileset $obj $lib_dir/i2c
add_files -norecurse -fileset $obj $lib_dir/mem
add_files -norecurse -fileset $obj $lib_dir/misc
add_files -norecurse -fileset $obj $lib_dir/pci
add_files -norecurse -fileset $obj $lib_dir/rffe
add_files -norecurse -fileset $obj $lib_dir/spi
add_files -norecurse -fileset $obj $lib_dir/uart
add_files -norecurse -fileset $obj $lib_dir/usb
add_files -norecurse -fileset $obj $lib_dir/xilinx
add_files -norecurse -fileset $obj [list \
    [file normalize "$origin_dir/usdr_top_all.v"] \
    [file normalize "$origin_dir/app_usdr_pcie.v"] \
    [file normalize "$root_dir/hw/usdr_app_generic_us.v"] \
    [file normalize "$origin_dir/usdr_rx_chain.v"] \
    [file normalize "$origin_dir/usdr_rx_chain_ex.v"] \
    [file normalize "$origin_dir/usdr_tx_chain.v"] \
    [file normalize "$origin_dir/usdr_tx_chain_ex.v"] \
]

set_property include_dirs $root_dir/hw/ $obj
set_property "top" "usdr_top_all" $obj


if {[string equal [get_filesets -quiet constrs_1] ""]} {
  create_fileset -constrset constrs_1
}

if {[string trim $usdr_defines] ne ""} {
    set_property verilog_define $usdr_defines [current_fileset]
}

import_ip $origin_dir/ip/blk_mem_gen_nrx/blk_mem_gen_nrx.xci -quiet
import_ip $origin_dir/ip/blk_mem_gen_ntx/blk_mem_gen_ntx.xci -quiet
import_ip $origin_dir/ip/blk_mem_gen_usb/blk_mem_gen_usb.xci -quiet
import_ip $origin_dir/ip/blk_mem_gen_ntx_64_64_2/blk_mem_gen_ntx_64_64_2.xci -quiet
import_ip $origin_dir/ip/cordic_0/cordic_0.xci -quiet
import_ip $origin_dir/ip/cordic_1/cordic_1.xci -quiet
import_ip $origin_dir/ip/pcie_7x_0/pcie_7x_0.xci -quiet
import_ip $origin_dir/$usdr_xfft_xci -quiet

import_ip $origin_dir/ip/vio_usb/vio_usb.xci -quiet
import_ip $origin_dir/ip/vio_startup/vio_startup.xci -quiet


upgrade_ip [get_ips blk_mem_gen_nrx]
upgrade_ip [get_ips blk_mem_gen_ntx]
upgrade_ip [get_ips blk_mem_gen_usb]
upgrade_ip [get_ips blk_mem_gen_ntx_64_64_2]
upgrade_ip [get_ips cordic_0]
upgrade_ip [get_ips cordic_1]
upgrade_ip [get_ips pcie_7x_0]
upgrade_ip [get_ips xfft_0]

upgrade_ip [get_ips vio_startup]
upgrade_ip [get_ips vio_usb]


set obj [get_filesets constrs_1]

# Board pinout and bitstream settings first, then the shared clocks and
# timing exceptions, then the multiboot settings; Vivado reads constraint
# files in this order.
foreach xdc [list $usdr_xdc usdr_impl.xdc $usdr_boot_xdc] {
    set xdc_file [file normalize "$origin_dir/$xdc"]
    add_files -norecurse -fileset $obj $xdc_file
    set_property "file_type" "XDC" [get_files -of_objects [get_filesets constrs_1] [list "*$xdc_file"]]
}


# Set the strategy first: applying a strategy resets the run's step options.
if {$usdr_impl_strategy ne ""} {
    set_property strategy $usdr_impl_strategy [get_runs impl_1]
}
set_property STEPS.WRITE_BITSTREAM.ARGS.BIN_FILE true [get_runs impl_1]


report_ip_status
