# SPDX-License-Identifier: CERN-OHL-P
#
# Multiboot settings of the GOLD (golden, fallback) image, stored at flash
# address 0. After power-up the FPGA loads this image first; its IPROG command
# then jumps to the master image at NEXT_CONFIG_ADDR. If the master image
# fails to configure, the FPGA falls back to this one.
#
# NEXT_CONFIG_ADDR is the flash address of the master image: the gold .bin
# must be no larger than this (scripts/write_images.tcl checks it).
#
# Only multiboot settings belong here. scripts/build_all.sh -m applies this
# file to the routed design to write <board>_<fpga>_gold.bin; the matching
# *_boot_master.xdc gives the master image.
set_property BITSTREAM.CONFIG.NEXT_CONFIG_ADDR   0x1C0000   [current_design]
set_property BITSTREAM.CONFIG.NEXT_CONFIG_REBOOT ENABLE     [current_design]
set_property BITSTREAM.CONFIG.TIMER_CFG          0x002fbd0  [current_design]
set_property BITSTREAM.CONFIG.CONFIGFALLBACK     ENABLE     [current_design]
