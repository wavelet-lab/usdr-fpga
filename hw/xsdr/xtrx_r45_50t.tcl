set fpga_part      "xc7a50tcpg236-2"
set project_name   "xtrx_r45_50t_top"
set sdr_top_module "xtrx_r45_top"
set xdc_top_file   "io_xtrx_r45_ucf.xdc"
set pcie_core      "pcie_7x_0"
set impl_strategy  "Performance_Explore"
set xsdr_defines   { FE_TX_IPCORE=fe_ext_tx2 DEBUG_PCIE=1 }

source ./xsdr_common.tcl

add_files -norecurse -fileset [get_filesets sources_1] [file normalize "$origin_dir/xtrx_init_pme_va3p0.v"]
