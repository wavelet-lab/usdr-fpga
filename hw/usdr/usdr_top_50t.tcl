set fpga_part      "xc7a50tcpg236-2"
set project_name   "usdr_50t"
set project_dir    "[file dirname [info script]]/usdr_50t"
set usdr_defines   { FE_TX_IPCORE=fe_ext_tx2 DEBUG_PCIE=1 }
set usdr_xdc       "usdr_ucf_r3.xdc"
set usdr_xfft_xci  "ip/xfft_0/xfft_0.xci"
# The Vivado default strategy fails setup on the usb_dir input paths
# (WNS -0.34 ns), and Congestion_SpreadLogic_high, used for the 35t builds,
# fails setup in the TX FIR and the PCIe RX pipeline (WNS -0.21 ns). This
# strategy meets timing after its post-route phys_opt step.
set usdr_impl_strategy "Performance_ExplorePostRoutePhysOpt"

source [file join [file dirname [info script]] usdr_top.tcl]
