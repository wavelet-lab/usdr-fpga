# uSDR implementation constraints shared by all board revisions: clocks,
# clock relationships, ULPI I/O timing and timing exceptions.
# Board pinout and bitstream/flash settings live in usdr_ucf_r<rev>.xdc,
# which usdr_top.tcl adds to constrs_1 before this file.

set_property LOC MMCME2_ADV_X1Y1 [get_cells xilinx_pci_mmcm/mmcm_i]

set_false_path -to [get_pins {xilinx_pci_mmcm/pclk_i1_bufgctrl.pclk_i1/S0}]
set_false_path -to [get_pins {xilinx_pci_mmcm/pclk_i1_bufgctrl.pclk_i1/S1}]

create_clock -name cfg_mclk -period 12  [get_pins STARTUPE2_inst/CFGMCLK]

# create_clock -name usb_clk   -period 16 [get_ports usb_clk]
create_clock -name lms_rxclk -period 5  [get_ports rxclk_f]
create_clock -name lms_txclk -period 5  [get_ports txclk_ref]

create_clock -name sysref_clk -period 10 [get_ports sys_clk_p]


# USB3333 and USB3317 share these constraints in ULPI clock-output mode.
# Both PHYs drive 60 MHz CLKOUT and transfer data on the rising edge.
# A 26 MHz board REFCLK works for both PHYs with USB3333 REF[0] set to 1.
set ulpi_period 16.666
create_clock -name usb_clk -period $ulpi_period [get_ports usb_clk]

# Datasheet values below are in ns, ordered USB3333 then USB3317
# (DS00001880A Table 4-4 and DS00002366A Table 4-3, clock-output mode).
# Use 0 ns for the unspecified USB3333 minimum clock-to-out.
set ulpi_tco_min [expr {min(0.0, 1.5)}]
set ulpi_tco_max [expr {max(6.0, 3.5)}]
set ulpi_phy_setup 5.0
set ulpi_phy_hold  0.0
set ulpi_pcb_trace_max 0.6

# Input arrival is PHY clock-to-out plus signal flight minus clock flight.
# Bound each PCB trace from 0 to ulpi_pcb_trace_max pending board timing data.
set ulpi_inputs [get_ports {usb_d[*] usb_dir usb_nxt}]
set_input_delay -clock [get_clocks usb_clk] -min [expr {$ulpi_tco_min - $ulpi_pcb_trace_max}] $ulpi_inputs
set_input_delay -clock [get_clocks usb_clk] -max [expr {$ulpi_tco_max + $ulpi_pcb_trace_max}] $ulpi_inputs

# For FPGA outputs, CLKOUT travels to the FPGA before DATA/STP travels back.
# Add both maximum trace delays to setup. The minimum flight budget is zero.
# STP is driven or tri-stated by the FPGA and its input buffer is unused.
set ulpi_outputs [get_ports {usb_d[*] usb_stp}]
set_output_delay -clock [get_clocks usb_clk] -min [expr {0.0 - $ulpi_phy_hold}] $ulpi_outputs
set_output_delay -clock [get_clocks usb_clk] -max [expr {$ulpi_phy_setup + 2 * $ulpi_pcb_trace_max}] $ulpi_outputs

# DIR directly switches the DATA output enables during the one-clock bus
# turnaround (Section 6.1.1). Vivado includes the output delay above in
# set_max_delay, so add back the 5 ns PHY data setup for these enable paths.
set ulpi_tristate_pins [get_pins \
    -of_objects [get_cells -hier -filter {REF_NAME == IOBUF || REF_NAME == OBUFT}] \
    -filter {REF_PIN_NAME == T}]
set_max_delay [expr {$ulpi_period + $ulpi_phy_setup}] -from [get_ports usb_dir] \
    -through $ulpi_tristate_pins -to [get_ports {usb_d[*]}]
# Pair the max exception with the same-edge hold requirement. Without the
# explicit min exception, Vivado reports usb_dir as partially constrained.
set_min_delay 0.0 -from [get_ports usb_dir] \
    -through $ulpi_tristate_pins -to [get_ports {usb_d[*]}]

# RESETB is asynchronous on both PHYs. Reset sequencing requires a low pulse
# of at least 1 us on either part.
set_false_path -to [get_ports usb_nrst]

# Pack the ULPI DATA output registers into the I/O blocks for clock-to-out timing.
set_property IOB TRUE [get_cells -hier -filter {NAME =~ */usb2_phy_chirp/phy_do_reg*}]
# set_property IOB TRUE [get_cells {common/app/gen_app/usb2_present.usb2_core/usb2_ulpi_usbeps/usb2_phy_chirp/phy_stp_reg}]



#create_generated_clock -name clk_125mhz_x0y0 [get_pins xilinx_pci_mmcm/mmcm_i/CLKOUT0]
#create_generated_clock -name clk_250mhz_x0y0 [get_pins xilinx_pci_mmcm/mmcm_i/CLKOUT1]
#create_generated_clock -name clk_dsp         [get_pins xilinx_pci_mmcm/mmcm_i/CLKOUT6]
#
#create_generated_clock -name clk_125mhz_mux_x0y0 \
#                        -source [get_pins xilinx_pci_mmcm/pclk_i1_bufgctrl.pclk_i1/I0] \
#                        -divide_by 1 \
#                        [get_pins xilinx_pci_mmcm/pclk_i1_bufgctrl.pclk_i1/O]

#create_generated_clock -name clk_250mhz_mux_x0y0 \
#                        -source [get_pins xilinx_pci_mmcm/pclk_i1_bufgctrl.pclk_i1/I1] \
#                        -divide_by 1 -add -master_clock [get_clocks clk_250mhz_x0y0] \
#                        [get_pins xilinx_pci_mmcm/pclk_i1_bufgctrl.pclk_i1/O]


#create_generated_clock -name clk_250mhz_mux_x0y0 \
#                        -source [get_pins pclk_i1_bufgctrl.pclk_i1/I1] \
#                        -divide_by 1 -add -master_clock [get_clocks -of [get_pins pclk_i1_bufgctrl.pclk_i1/I1]] \
#                        [get_pins pclk_i1_bufgctrl.pclk_i1/O]
                        
#set_clock_groups -name pcieclkmux -physically_exclusive -group clk_125mhz_mux_x0y0 -group clk_250mhz_mux_x0y0

#create_generated_clock -name userclk1 [get_pins xilinx_pci_mmcm/mmcm_i/CLKOUT2]

#create_generated_clock -name clk_125mhz_x0y0 [get_pins xilinx_pci_mmcm/mmcm_i/CLKOUT0]
#create_generated_clock -name clk_250mhz_x0y0 [get_pins xilinx_pci_mmcm/mmcm_i/CLKOUT1]
# create_generated_clock -name clk_dsp         [get_pins xilinx_pci_mmcm/mmcm_i/CLKOUT6]

create_generated_clock -name clk_125mhz_x0y0_e \
                       -master_clock [get_clocks -of [get_pins xilinx_pci_mmcm/mmcm_i/CLKIN2]] \
                       [get_pins xilinx_pci_mmcm/mmcm_i/CLKOUT0]
create_generated_clock -name clk_125mhz_x0y0_u \
                       -master_clock [get_clocks usb_clk] \
                       [get_pins xilinx_pci_mmcm/mmcm_i/CLKOUT0]
set_clock_groups -name clk_125mhz_x0y0 -physically_exclusive -group clk_125mhz_x0y0_e -group clk_125mhz_x0y0_u
create_generated_clock -name clk_250mhz_x0y0_e \
                       -master_clock [get_clocks -of [get_pins xilinx_pci_mmcm/mmcm_i/CLKIN2]] \
                       [get_pins xilinx_pci_mmcm/mmcm_i/CLKOUT1]
create_generated_clock -name clk_250mhz_x0y0_u \
                       -master_clock [get_clocks usb_clk] \
                       [get_pins xilinx_pci_mmcm/mmcm_i/CLKOUT1]
set_clock_groups -name clk_250mhz_x0y0 -physically_exclusive -group clk_250mhz_x0y0_e -group clk_250mhz_x0y0_u



create_generated_clock -name clk_125mhz_mux_x0y0 \
                        -source [get_pins xilinx_pci_mmcm/pclk_i1_bufgctrl.pclk_i1/I0] \
                        -divide_by 1 \
                        [get_pins xilinx_pci_mmcm/pclk_i1_bufgctrl.pclk_i1/O]

create_generated_clock -name clk_250mhz_mux_x0y0_e \
                        -source [get_pins xilinx_pci_mmcm/pclk_i1_bufgctrl.pclk_i1/I1] \
                        -divide_by 1  -add -master_clock [get_clocks clk_250mhz_x0y0_e] \
                        [get_pins xilinx_pci_mmcm/pclk_i1_bufgctrl.pclk_i1/O]

create_generated_clock -name clk_250mhz_mux_x0y0_u \
                        -source [get_pins xilinx_pci_mmcm/pclk_i1_bufgctrl.pclk_i1/I1] \
                        -divide_by 1  -add -master_clock [get_clocks clk_250mhz_x0y0_u] \
                        [get_pins xilinx_pci_mmcm/pclk_i1_bufgctrl.pclk_i1/O]

#create_generated_clock -name clk_250mhz_mux_x0y0 \
#                        -source [get_pins pclk_i1_bufgctrl.pclk_i1/I1] \
#                        -divide_by 1 -add -master_clock [get_clocks -of [get_pins pclk_i1_bufgctrl.pclk_i1/I1]] \
#                        [get_pins pclk_i1_bufgctrl.pclk_i1/O]
                        
#set_clock_groups -name pcieclkmux -physically_exclusive -group clk_125mhz_mux_x0y0 -group clk_250mhz_mux_x0y0_e -group clk_250mhz_mux_x0y0_u
set_clock_groups -name pcieclkmux0 -physically_exclusive -group  [get_clocks {clk_125mhz_mux_x0y0 clk_250mhz_mux_x0y0_u}]
set_clock_groups -name pcieclkmux1 -physically_exclusive -group  [get_clocks {clk_125mhz_mux_x0y0 clk_250mhz_mux_x0y0_e}] 
set_clock_groups -name pcieclkmux2 -physically_exclusive -group  [get_clocks {clk_250mhz_mux_x0y0_u clk_250mhz_mux_x0y0_e}] 

#create_generated_clock -name userclk1 [get_pins xilinx_pci_mmcm/mmcm_i/CLKOUT2]

create_generated_clock -name userclk1 \
                        -master_clock [get_clocks -of [get_pins xilinx_pci_mmcm/mmcm_i/CLKIN2]] \
                        [get_pins xilinx_pci_mmcm/mmcm_i/CLKOUT2]
                        
create_generated_clock -name userclk1_u \
                        -master_clock [get_clocks usb_clk] \
                        [get_pins xilinx_pci_mmcm/mmcm_i/CLKOUT2]                       
                                     
set_clock_groups -name userclkmux -physically_exclusive -group userclk1 -group userclk1_u
                    
create_generated_clock -name clk_dsp_e \
                       -master_clock [get_clocks -of [get_pins xilinx_pci_mmcm/mmcm_i/CLKIN2]] \
                       [get_pins xilinx_pci_mmcm/mmcm_i/CLKOUT6]
create_generated_clock -name clk_dsp_u \
                       -master_clock [get_clocks usb_clk] \
                       [get_pins xilinx_pci_mmcm/mmcm_i/CLKOUT6]
set_clock_groups -name clk_dsp -physically_exclusive -group clk_dsp_e -group clk_dsp_u

#########################################################


set_false_path -from [get_clocks cfg_mclk] -to [get_clocks clk_125mhz_x0y0_e]
set_false_path -from [get_clocks cfg_mclk] -to [get_clocks clk_125mhz_x0y0_u]
set_false_path -from [get_clocks cfg_mclk] -to [get_clocks clk_250mhz_x0y0_e]
set_false_path -from [get_clocks cfg_mclk] -to [get_clocks clk_250mhz_x0y0_u]


#########################################################

# RX/TX <-> DSP

set_false_path -from [get_clocks clk_dsp_e] -to [get_clocks lms_rxclk]
set_false_path -from [get_clocks lms_rxclk] -to [get_clocks clk_dsp_e]

set_false_path -from [get_clocks clk_dsp_e] -to [get_clocks lms_txclk]
set_false_path -from [get_clocks lms_txclk] -to [get_clocks clk_dsp_e]

set_false_path -from [get_clocks clk_dsp_u] -to [get_clocks lms_rxclk]
set_false_path -from [get_clocks lms_rxclk] -to [get_clocks clk_dsp_u]

set_false_path -from [get_clocks clk_dsp_u] -to [get_clocks lms_txclk]
set_false_path -from [get_clocks lms_txclk] -to [get_clocks clk_dsp_u]

# MCFG <-> USERCLK

set_false_path -from [get_clocks userclk1] -to [get_clocks cfg_mclk]
set_false_path -from [get_clocks cfg_mclk] -to [get_clocks userclk1]

set_false_path -from [get_clocks userclk1_u] -to [get_clocks cfg_mclk]
set_false_path -from [get_clocks cfg_mclk] -to [get_clocks userclk1_u]

# RX/TX <-> USERCLK

set_false_path -from [get_clocks userclk1] -to [get_clocks lms_rxclk]
set_false_path -from [get_clocks lms_rxclk] -to [get_clocks userclk1]

set_false_path -from [get_clocks userclk1] -to [get_clocks lms_txclk]
set_false_path -from [get_clocks lms_txclk] -to [get_clocks userclk1]

set_false_path -from [get_clocks userclk1_u] -to [get_clocks lms_rxclk]
set_false_path -from [get_clocks lms_rxclk] -to [get_clocks userclk1_u]

set_false_path -from [get_clocks userclk1_u] -to [get_clocks lms_txclk]
set_false_path -from [get_clocks lms_txclk] -to [get_clocks userclk1_u]


set_false_path -from [get_clocks clk_dsp_e]  -to [get_clocks clk_div_o]
set_false_path -from [get_clocks clk_div_o]  -to [get_clocks clk_dsp_e]
set_false_path -from [get_clocks clk_dsp_u]  -to [get_clocks clk_div_o]
set_false_path -from [get_clocks clk_div_o]  -to [get_clocks clk_dsp_u]
set_false_path -from [get_clocks userclk1]   -to [get_clocks clk_div_o]
set_false_path -from [get_clocks clk_div_o]  -to [get_clocks userclk1]
set_false_path -from [get_clocks userclk1_u] -to [get_clocks clk_div_o]
set_false_path -from [get_clocks clk_div_o]  -to [get_clocks userclk1_u]

set_false_path -from [get_clocks clk_dsp_e]   -to [get_clocks clk_div_o_1]
set_false_path -from [get_clocks clk_div_o_1] -to [get_clocks clk_dsp_e]
set_false_path -from [get_clocks clk_dsp_u]   -to [get_clocks clk_div_o_1]
set_false_path -from [get_clocks clk_div_o_1] -to [get_clocks clk_dsp_u]
set_false_path -from [get_clocks userclk1]    -to [get_clocks clk_div_o_1]
set_false_path -from [get_clocks clk_div_o_1] -to [get_clocks userclk1]
set_false_path -from [get_clocks userclk1_u]  -to [get_clocks clk_div_o_1]
set_false_path -from [get_clocks clk_div_o_1] -to [get_clocks userclk1_u]

set_false_path -from [get_clocks clk_dsp_e] -to [get_clocks fir_adc_clk]
set_false_path -from [get_clocks fir_adc_clk] -to [get_clocks clk_dsp_e]
set_false_path -from [get_clocks clk_dsp_u] -to [get_clocks fir_adc_clk]
set_false_path -from [get_clocks fir_adc_clk] -to [get_clocks clk_dsp_u]
set_false_path -from [get_clocks userclk1] -to [get_clocks fir_adc_clk]
set_false_path -from [get_clocks fir_adc_clk] -to [get_clocks userclk1]
set_false_path -from [get_clocks userclk1_u] -to [get_clocks fir_adc_clk]
set_false_path -from [get_clocks fir_adc_clk] -to [get_clocks userclk1_u]


set_false_path -from [get_clocks userclk1]    -to [get_clocks clk_div_ndiv]
set_false_path -from [get_clocks clk_div_ndiv] -to [get_clocks userclk1]
set_false_path -from [get_clocks userclk1_u]  -to [get_clocks clk_div_ndiv]
set_false_path -from [get_clocks clk_div_ndiv] -to [get_clocks userclk1_u]

# lms_rxclk/lms_txclk <-> their /2 BUFR+BUFG clocks (clk_div_o, clk_div_o_1).
# The clocks are related, so Vivado times these crossings as synchronous paths
# with ~0.8 ns of BUFR/BUFG skew. Every path between each pair goes through a
# CDC structure: the rx_chain/out_fifo and tx_chain/in_fifo axis_cc_fifo
# (Gray-coded pointers through ASYNC_REG synchronizers; RAM data is read only
# after the write pointer has crossed) and the enable_sync synchronizer.
# Bound the data path to one fast-clock period. -datapath_only drops the
# same-edge hold check, which does not apply to these crossings.
set_max_delay -datapath_only -from [get_clocks lms_rxclk]   -to [get_clocks clk_div_o]   5.0
set_max_delay -datapath_only -from [get_clocks clk_div_o]   -to [get_clocks lms_rxclk]   5.0
set_max_delay -datapath_only -from [get_clocks lms_txclk]   -to [get_clocks clk_div_o_1] 5.0
set_max_delay -datapath_only -from [get_clocks clk_div_o_1] -to [get_clocks lms_txclk]   5.0

# DSP <-> USERCLK

set_false_path -from [get_clocks userclk1] -to [get_clocks clk_dsp_e]
set_false_path -from [get_clocks clk_dsp_e] -to [get_clocks userclk1]

set_false_path -from [get_clocks userclk1_u] -to [get_clocks clk_dsp_e]
set_false_path -from [get_clocks clk_dsp_e] -to [get_clocks userclk1_u]

set_false_path -from [get_clocks userclk1] -to [get_clocks clk_dsp_u]
set_false_path -from [get_clocks clk_dsp_u] -to [get_clocks userclk1]

set_false_path -from [get_clocks userclk1_u] -to [get_clocks clk_dsp_u]
set_false_path -from [get_clocks clk_dsp_u] -to [get_clocks userclk1_u]


# USB CLK
set_false_path -from [get_clocks userclk1] -to [get_clocks usb_clk]
set_false_path -from [get_clocks usb_clk] -to [get_clocks userclk1]

set_false_path -from [get_clocks userclk1_u] -to [get_clocks usb_clk]
set_false_path -from [get_clocks usb_clk] -to [get_clocks userclk1_u]

set_false_path -from [get_clocks usb_clk] -to [get_clocks cfg_mclk]
set_false_path -from [get_clocks cfg_mclk] -to [get_clocks usb_clk]


# TX PA front end control pins: static levels driven straight from the
# IGPO_TXPAFE_CTRL register (internal GPO 12 of app_usdr_pcie.v, bits
# [7], [2:0] = igpo_data[103], [98:96]), asynchronous to the outside.
set_false_path -from [get_cells {app/gen_app/igpo_data_reg[96] \
                                 app/gen_app/igpo_data_reg[97] \
                                 app/gen_app/igpo_data_reg[98] \
                                 app/gen_app/igpo_data_reg[103]}] \
               -to [get_ports {gpio[4] gpio[13] gpled[1]}]


# We need a free running clock for proper debug hub initialization
connect_debug_port dbg_hub/clk [get_nets user_clk_pcie]
