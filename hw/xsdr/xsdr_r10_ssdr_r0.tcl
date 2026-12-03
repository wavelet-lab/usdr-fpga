set fpga_part      "xc7a50tcpg236-2"
set project_name   "xsdr_r10_ssdr_r0_top"
set sdr_top_module "xsdr_r10_ssdr_r0_top"
set xdc_top_file   "io_xsdr_r1_ssdr_r0_ucf.xdc"
set pcie_core      "pcie_7x_0"
set xsdr_defines   { FE_TX_IPCORE=fe_ext_tx2 DEBUG_PCIE=1 }

source ./xsdr_common.tcl


