set fpga_part      "xc7a35tcpg236-2"
set project_name   "usdr_r2"
set project_dir    "[file dirname [info script]]/usdr_r2"
set usdr_defines   { FE_TX_IPCORE=fe_ext_tx2 DEBUG_PCIE=1 }
set usdr_xdc       "usdr_ucf_r2.xdc"
set usdr_boot_xdc  "usdr_boot_master.xdc"
set usdr_xfft_xci  "ip/xfft_0_no_ramb/xfft_0.xci"
# The no-BRAM FFT fills the 35t to ~90% slices; this strategy meets
# setup and hold there, the Vivado default fails hold.
set usdr_impl_strategy "Congestion_SpreadLogic_high"

source [file join [file dirname [info script]] usdr_top.tcl]
