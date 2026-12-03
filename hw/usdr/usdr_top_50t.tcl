set fpga_part      "xc7a50tcpg236-2"
set project_name   "usdr_50t"
set project_dir    "[file dirname [info script]]/usdr_50t"
set usdr_defines   { FE_TX_IPCORE=fe_ext_tx2 DEBUG_PCIE=1 }
set usdr_xdc       "usdr_ucf_r3.xdc"
set usdr_xfft_xci  "ip/xfft_0/xfft_0.xci"

source [file join [file dirname [info script]] usdr_top.tcl]
