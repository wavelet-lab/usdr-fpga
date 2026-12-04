set_property BITSTREAM.CONFIG.UNUSEDPIN        Pullup    [current_design]
set_property BITSTREAM.CONFIG.EXTMASTERCCLK_EN Disable   [current_design]
set_property BITSTREAM.CONFIG.CONFIGRATE       66        [current_design]
set_property BITSTREAM.GENERAL.COMPRESS        TRUE      [current_design]
set_property BITSTREAM.CONFIG.SPI_FALL_EDGE    YES       [current_design]
set_property BITSTREAM.CONFIG.SPI_BUSWIDTH     4         [current_design]
set_property BITSTREAM.config.SPI_opcode       0x6B      [current_design ]
set_property BITSTREAM.CONFIG.USR_ACCESS       timestamp [current_design]

set_property CFGBVS           VCCO [current_design]
set_property CONFIG_VOLTAGE   3.3  [current_design]


# Bitstream configuration GOLDEN
 set_property BITSTREAM.CONFIG.NEXT_CONFIG_ADDR   0x1C0000    [current_design]
 set_property BITSTREAM.CONFIG.NEXT_CONFIG_REBOOT ENABLE      [current_design]
 set_property BITSTREAM.CONFIG.TIMER_CFG          0x002fbd0   [current_design]
 set_property BITSTREAM.CONFIG.CONFIGFALLBACK     ENABLE      [current_design]

# operational
# set_property BITSTREAM.CONFIG.TIMER_CFG           0x4001fbd0  [current_design]
# set_property BITSTREAM.CONFIG.CONFIGFALLBACK      ENABLE      [current_design]


set_property BITSTREAM.CONFIG.USR_ACCESS           timestamp   [current_design]

# CLOCKS
###########################################################
# IO types
###########################################################

set VIO_CMOS_TYPE        LVCMOS25
set VIO_CMOS_LML_DRIVE   12

set VIO_LML1_TYPE        LVCMOS25
set VIO_LML2_TYPE        LVCMOS25

###########################################################
# PCIexpress (3.3V) Pinout and Related I/O Constraints
###########################################################

# system reset PCI_PERST#
set_property IOSTANDARD  $VIO_CMOS_TYPE [get_ports sys_rst_n]
set_property PULLUP      true           [get_ports sys_rst_n]
set_property PACKAGE_PIN T3             [get_ports sys_rst_n]

# PCI_REF_CLK
set_property PACKAGE_PIN A8 [get_ports sys_clk_n]
set_property PACKAGE_PIN B8 [get_ports sys_clk_p]


##########################################################
# USB PHY (1.8-3.3V) (BANK 16)
##########################################################
set_property IOSTANDARD $VIO_CMOS_TYPE [get_ports {usb_d[*] usb_clk usb_dir usb_stp usb_nxt}]

set_property PACKAGE_PIN A14 [get_ports usb_d[6]]
set_property PACKAGE_PIN A15 [get_ports usb_d[5]]
set_property PACKAGE_PIN C15 [get_ports usb_d[7]]
set_property PACKAGE_PIN B15 [get_ports usb_d[4]]
set_property PACKAGE_PIN A16 [get_ports usb_d[3]]
set_property PACKAGE_PIN A17 [get_ports usb_d[1]]
set_property PACKAGE_PIN C16 [get_ports usb_clk]
set_property PACKAGE_PIN B16 [get_ports usb_d[2]]
set_property PACKAGE_PIN C17 [get_ports usb_stp]
set_property PACKAGE_PIN B17 [get_ports usb_d[0]]
set_property PACKAGE_PIN B18 [get_ports usb_dir]
set_property PACKAGE_PIN A18 [get_ports usb_nxt]

# (BANK14)
set_property IOSTANDARD $VIO_CMOS_TYPE [get_ports usb_nrst]
set_property IOSTANDARD $VIO_CMOS_TYPE [get_ports usb_26m]

set_property PACKAGE_PIN M18 [get_ports usb_nrst]
set_property PACKAGE_PIN E19 [get_ports usb_26m]

set_property PULLUP   true [get_ports usb_stp]
set_property PULLDOWN true [get_ports usb_nrst]


##########################################################
# GPS module (BANK35)
##########################################################
set_property IOSTANDARD LVCMOS33 [get_ports gps_pps]
set_property IOSTANDARD LVCMOS33 [get_ports gps_txd]
set_property IOSTANDARD LVCMOS33 [get_ports gps_rxd]

set_property PULLDOWN true [get_ports gps_pps]
set_property PULLUP   true [get_ports gps_txd]
set_property PULLUP   true [get_ports gps_rxd]

set_property PACKAGE_PIN P3 [get_ports gps_pps]
set_property PACKAGE_PIN N2 [get_ports gps_txd]
set_property PACKAGE_PIN L1 [get_ports gps_rxd]


##########################################################
# GPIO (BANK35)
##########################################################
# gpio1  - 1pps_i (sync in)
# gpio2  - 1pps_o (sync out)
# gpio3  - TDD_P
# gpio4  - TDD_N
# gpio5  - LED_WWAN
# gpio6  - LED_WLAN
# gpio7  - LED_WPAN
# gpio8  - general (smb_data)
# gpio9  - G9_P
# gpio10 - G9_N
# gpio11 - G11_P
# gpio12 - G11_N

set_property IOSTANDARD LVCMOS33 [get_ports gpio[*]]


set_property PACKAGE_PIN M3 [get_ports gpio[0]]
set_property PACKAGE_PIN L3 [get_ports gpio[1]]
set_property PACKAGE_PIN H2 [get_ports gpio[2]]
set_property PACKAGE_PIN J2 [get_ports gpio[3]]
set_property PACKAGE_PIN G3 [get_ports gpio[4]]
set_property PACKAGE_PIN M2 [get_ports gpio[5]]
set_property PACKAGE_PIN G2 [get_ports gpio[6]]
set_property PACKAGE_PIN N3 [get_ports gpio[7]]
set_property PACKAGE_PIN H1 [get_ports gpio[8]]
set_property PACKAGE_PIN J1 [get_ports gpio[9]]
set_property PACKAGE_PIN K2 [get_ports gpio[10]]
set_property PACKAGE_PIN L2 [get_ports gpio[11]]


##########################################################
# SKY13330 & SKY13384 switches (3.3V devided to 2.5V)
##########################################################
set_property IOSTANDARD LVCMOS33 [get_ports tx_switch]
set_property IOSTANDARD LVCMOS33 [get_ports rx_switch_1]
set_property IOSTANDARD LVCMOS33 [get_ports rx_switch_2]

set_property PACKAGE_PIN P1 [get_ports tx_switch]
set_property PACKAGE_PIN K3 [get_ports rx_switch_1]
set_property PACKAGE_PIN J3 [get_ports rx_switch_2]

set_property PULLUP true [get_ports tx_switch]
set_property PULLUP true [get_ports rx_switch_1]
set_property PULLUP true [get_ports rx_switch_2]

##########################################################
# BANK35 I2C BUS #1 (3.3V)
##########################################################
set_property IOSTANDARD LVCMOS33 [get_ports sda1]
set_property IOSTANDARD LVCMOS33 [get_ports scl1]

set_property PULLUP true [get_ports sda1]
set_property PULLUP true [get_ports scl1]

set_property PACKAGE_PIN N1 [get_ports sda1]
set_property PACKAGE_PIN M1 [get_ports scl1]


##########################################################
# FPGA FLASH N25Q256 (1.8-3.3V) BANK14
##########################################################
set_property IOSTANDARD $VIO_CMOS_TYPE [get_ports {flash_d[*]}]
set_property IOSTANDARD $VIO_CMOS_TYPE [get_ports flash_fcs_b]

set_property PACKAGE_PIN D18 [get_ports flash_d[0]]
set_property PACKAGE_PIN D19 [get_ports flash_d[1]]
set_property PACKAGE_PIN G18 [get_ports flash_d[2]]
set_property PACKAGE_PIN F18 [get_ports flash_d[3]]
set_property PACKAGE_PIN K19 [get_ports flash_fcs_b]

# AUX signals
set_property IOSTANDARD $VIO_CMOS_TYPE [get_ports fpga_clk_vctcxo]
set_property IOSTANDARD $VIO_CMOS_TYPE [get_ports en_tcxo]
set_property IOSTANDARD $VIO_CMOS_TYPE [get_ports ext_clk]
set_property IOSTANDARD $VIO_CMOS_TYPE [get_ports led_2]
# set_property IOSTANDARD $VIO_CMOS_TYPE [get_ports option]
# set_property IOSTANDARD $VIO_CMOS_TYPE [get_ports gpio13]
set_property IOSTANDARD $VIO_CMOS_TYPE [get_ports en_gps]
set_property IOSTANDARD $VIO_CMOS_TYPE [get_ports iovcc_sel]
set_property IOSTANDARD $VIO_CMOS_TYPE [get_ports en_smsigio]

set_property PACKAGE_PIN N17 [get_ports fpga_clk_vctcxo]
set_property PACKAGE_PIN R19 [get_ports en_tcxo]
set_property PACKAGE_PIN V17 [get_ports ext_clk]
set_property PACKAGE_PIN N18 [get_ports led_2]
# set_property PACKAGE_PIN V14 [get_ports option]
# set_property PACKAGE_PIN T17 [get_ports gpio13]
set_property PACKAGE_PIN L18 [get_ports en_gps]
set_property PACKAGE_PIN V19 [get_ports iovcc_sel]
set_property PACKAGE_PIN D17 [get_ports en_smsigio]


set_property PULLDOWN true [get_ports en_smsigio]
set_property PULLDOWN true [get_ports fpga_clk_vctcxo]
set_property PULLUP   true [get_ports en_tcxo]
set_property PULLDOWN true [get_ports ext_clk]



# I2C BUS #2
set_property IOSTANDARD $VIO_CMOS_TYPE [get_ports sda2]
set_property IOSTANDARD $VIO_CMOS_TYPE [get_ports scl2]

set_property PACKAGE_PIN U15 [get_ports sda2]
set_property PACKAGE_PIN U14 [get_ports scl2]

set_property PULLUP true [get_ports sda2]
set_property PULLUP true [get_ports scl2]


# SIM card (1.8V) BANK 34
# set_property IOSTANDARD $VIO_CMOS_TYPE [get_ports sim_mode]
# set_property IOSTANDARD $VIO_CMOS_TYPE [get_ports sim_enable]
# set_property IOSTANDARD $VIO_CMOS_TYPE [get_ports sim_clk]
# set_property IOSTANDARD $VIO_CMOS_TYPE [get_ports sim_reset]
# set_property IOSTANDARD $VIO_CMOS_TYPE [get_ports sim_data]

# set_property PACKAGE_PIN R3 [get_ports sim_mode]
# set_property PACKAGE_PIN U1 [get_ports sim_enable]
# set_property PACKAGE_PIN T1 [get_ports sim_clk]
# set_property PACKAGE_PIN R2 [get_ports sim_reset]
# set_property PACKAGE_PIN T2 [get_ports sim_data]

######################################################
# LMS7002M Pinout
######################################################
set_property PACKAGE_PIN W13 [get_ports lms_sen]
set_property PACKAGE_PIN W16 [get_ports lms_sdio]
set_property PACKAGE_PIN W15 [get_ports lms_sdo]
set_property PACKAGE_PIN W14 [get_ports lms_sclk]
set_property PACKAGE_PIN U19 [get_ports lms_reset_n]
set_property PACKAGE_PIN W17 [get_ports lms_ldo_en]
set_property PACKAGE_PIN W18 [get_ports lms_rxen]
set_property PACKAGE_PIN W19 [get_ports lms_txen]
#
# DIQ2 BANK34
#
set_property PACKAGE_PIN W2 [get_ports lml2_diq[0]]
set_property PACKAGE_PIN U2 [get_ports lml2_diq[1]]
set_property PACKAGE_PIN V3 [get_ports lml2_diq[2]]
set_property PACKAGE_PIN V4 [get_ports lml2_diq[3]]
set_property PACKAGE_PIN V5 [get_ports lml2_diq[4]]
set_property PACKAGE_PIN W7 [get_ports lml2_diq[5]]
set_property PACKAGE_PIN V2 [get_ports lml2_diq[6]]
set_property PACKAGE_PIN W4 [get_ports lml2_diq[7]]
set_property PACKAGE_PIN U5 [get_ports lml2_diq[8]]
set_property PACKAGE_PIN V8 [get_ports lml2_diq[9]]
set_property PACKAGE_PIN U7 [get_ports lml2_diq[10]]
set_property PACKAGE_PIN U8 [get_ports lml2_diq[11]]
set_property PACKAGE_PIN U4 [get_ports lml2_txnrx]
set_property PACKAGE_PIN U3 [get_ports lml2_iqsel]
set_property PACKAGE_PIN W5 [get_ports lml2_clk_m]
set_property PACKAGE_PIN W6 [get_ports lml2_clk_f]
#
# DIQ1 BANK14
#
set_property PACKAGE_PIN J19 [get_ports lml1_diq[0]]
set_property PACKAGE_PIN H17 [get_ports lml1_diq[1]]
set_property PACKAGE_PIN G17 [get_ports lml1_diq[2]]
set_property PACKAGE_PIN K17 [get_ports lml1_diq[3]]
set_property PACKAGE_PIN H19 [get_ports lml1_diq[4]]
set_property PACKAGE_PIN U16 [get_ports lml1_diq[5]]
set_property PACKAGE_PIN J17 [get_ports lml1_diq[6]]
set_property PACKAGE_PIN P19 [get_ports lml1_diq[7]]
set_property PACKAGE_PIN U17 [get_ports lml1_diq[8]]
set_property PACKAGE_PIN N19 [get_ports lml1_diq[9]]
set_property PACKAGE_PIN V15 [get_ports lml1_diq[10]]
set_property PACKAGE_PIN V16 [get_ports lml1_diq[11]]
set_property PACKAGE_PIN M19 [get_ports lml1_txnrx]
set_property PACKAGE_PIN P17 [get_ports lml1_iqsel]
set_property PACKAGE_PIN L17 [get_ports lml1_clk_m]
set_property PACKAGE_PIN G19 [get_ports lml1_clk_f]


## LMS constrains

# LMS SPI & reset logic
set_property IOSTANDARD $VIO_CMOS_TYPE [get_ports {lms_sen lms_sdio lms_sdo lms_sclk}]
set_property IOSTANDARD $VIO_CMOS_TYPE [get_ports {lms_reset_n lms_ldo_en}]
set_property IOSTANDARD $VIO_CMOS_TYPE [get_ports {lms_rxen lms_txen}]
set_property PULLUP   true             [get_ports {lms_sdio lms_sdo lms_sen}]

# LML Port 1
set_property IOSTANDARD $VIO_LML1_TYPE [get_ports {lml1_diq[*] lml1_clk_f lml1_iqsel lml1_txnrx lml1_clk_m}]
set_property SLEW  FAST                [get_ports {lml1_diq[*] lml1_clk_f lml1_iqsel}]
set_property DRIVE $VIO_CMOS_LML_DRIVE [get_ports {lml1_diq[*] lml1_clk_f lml1_iqsel}]

# LML Port 2
set_property IOSTANDARD $VIO_LML2_TYPE [get_ports {lml2_diq[*] lml2_clk_f lml2_iqsel lml2_txnrx lml2_clk_m }]
set_property SLEW  FAST                [get_ports {lml2_diq[*] lml2_clk_f lml2_iqsel}]
set_property DRIVE $VIO_CMOS_LML_DRIVE [get_ports {lml2_diq[*] lml2_clk_f lml2_iqsel}]



#########################################################################################
# implementation
set_false_path -from [get_ports sys_rst_n]

# XTRX builds ddr_reciver with EXTERNAL_CLOCKS=0 (SINGLE_MMCM=0), so
# xlnx_ddr_clock keeps iserdese2_clk, which samples the lml1_clk_m clock on its
# D input with the BUFIO copy of the same clock. The samples are the clock
# phase readback (clk_data_l); they are not synchronous data, so do not time
# them.
set_false_path -to [get_pins common/ddr_r/clk/iserdese2_clk/D]

# set_property LOC IN_FIFO_X0Y0    [get_cells common/lml_tx/rx_fifo.in_fifo]
# set_property LOC OUT_FIFO_X1Y1   [get_cells common/lml_rx/tx_fifo.out_fifo]

# set_property CLOCK_DEDICATED_ROUTE FALSE [get_nets common/phy/phy_lml_mclk_in2]



