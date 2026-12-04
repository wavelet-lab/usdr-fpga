# SPDX-License-Identifier: CERN-OHL-P
#
# Multiboot settings of the MASTER (operational, update) image, stored at the
# flash address the gold image's NEXT_CONFIG_ADDR points to. The configuration
# watchdog is on: if this image does not start, the FPGA falls back to the
# gold image at address 0.
#
# Only multiboot settings belong here. scripts/build_all.sh -m applies this
# file to the routed design to write <board>_<fpga>_master.bin; the matching
# *_boot_gold.xdc gives the gold image.
set_property BITSTREAM.CONFIG.TIMER_CFG          0x4001fbd0 [current_design]
set_property BITSTREAM.CONFIG.CONFIGFALLBACK     ENABLE     [current_design]
