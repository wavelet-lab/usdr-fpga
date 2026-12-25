set fpga_part      "xc7a35tcpg236-2"
set project_name   "ssdr_r1_top"
set sdr_top_module "ssdr_r0_top"
set xdc_top_file   "io_ssdr_r1_ucf.xdc"
set pcie_core      "pcie_7x_0"
set impl_strategy  "Performance_ExplorePostRoutePhysOpt"
set xsdr_defines   { FE_TX_IPCORE=fe_ext_tx2 DEBUG_PCIE=1 }

source ./xsdr_common.tcl

set_property generic SSDR_R1=1 [current_fileset]
