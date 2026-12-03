set fpga_part      "xc7a35tcpg236-2"
set project_name   "usdr_35t"
set project_dir    "[file dirname [info script]]/usdr_35t"
set usdr_defines   { FE_TX_IPCORE=fe_ext_tx2 DEBUG_PCIE=1 }

source [file join [file dirname [info script]] usdr_top.tcl]
