set fpga_part      "xcau7p-fcva289-2-e"
set project_name   "ssdr_r3_top"
set sdr_top_module "ssdr_r2_top"
set xdc_top_file   "io_ssdr_r3_ucf.xdc"
set boot_xdc_file  "ssdr_r3_boot_gold.xdc"
set pcie_core      "pcie4c_uscale_plus_0"
set impl_strategy  "Performance_RefinePlacement"
set xsdr_defines   { FE_TX_IPCORE=fe_ext_tx2 DEBUG_PCIE=1 }

source ./xsdr_common.tcl


