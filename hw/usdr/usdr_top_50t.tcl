set fpga_part      "xc7a50tcpg236-2"
set project_name   "usdr_50t"
set project_dir    "[file dirname [info script]]/usdr_50t"
set usdr_defines   { FE_TX_IPCORE=fe_ext_tx2 DEBUG_PCIE=1 }
set usdr_xdc       "usdr_ucf_r3.xdc"
set usdr_xfft_xci  "ip/xfft_0/xfft_0.xci"
# The Vivado default strategy fails setup on the usb_dir input paths
# (WNS -0.34 ns); this one, also used for the 35t builds, meets timing.
set usdr_impl_strategy "Congestion_SpreadLogic_high"

source [file join [file dirname [info script]] usdr_top.tcl]
