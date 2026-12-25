// SPDX-License-Identifier: CERN-OHL-P
//
// Simulation top of the uSDR board: app_usdr_pcie with the parameters of
// hw/usdr/usdr_top_all.v, without the PCIe hard core, clocking and IO buffers.
// The simulation daemon drives the PCIe user interface with TLPs and
// models the chips behind the SPI, I2C, UART, RFFE and LMS6002D sample pins.
//
// usb_mode = 1 is the USB startup mode of the board (no PCIe link at power
// on): the application is reached through the ULPI PHY, which the daemon
// models together with the USB host.

module vsim_usdr #(
    parameter [7:0] DEVICE_ID       = 8'h2f,
    // What the board_rev straps of a rev3 / rev4 board select in usdr_top_all.v
    parameter [7:0] DEVICE_REVISION = 8'd3
)(
    input         clk_master,       // PCIe user clock, 125 MHz
    input         clk_dsp,
    input         reset,

    // PCIe core user interface (7-Series, 64 bit)
    input  [63:0] pcie_rx_tdata,    // core -> application
    input  [1:0]  pcie_rx_tkeep,
    input         pcie_rx_tlast,
    input         pcie_rx_tvalid,
    output        pcie_rx_tready,
    input         pcie_rx_bar0_hit,

    output [63:0] pcie_tx_tdata,    // application -> core
    output [1:0]  pcie_tx_tkeep,
    output        pcie_tx_tlast,
    output        pcie_tx_tvalid,
    input         pcie_tx_tready,

    input  [15:0] cfg_completer_id,
    input  [2:0]  cfg_max_payload_size,
    input  [2:0]  cfg_max_read_req_size,
    input         cfg_interrupt_msienable,
    input  [2:0]  cfg_interrupt_mmenable,
    output        cfg_interrupt,
    output [7:0]  cfg_interrupt_di,
    input         cfg_interrupt_rdy,

    // LMS6002D sample ports (I/Q multiplexed, IQSEL marks the frame)
    input         rx_clk,
    input  [11:0] rxd,
    input         rxiqsel,
    output        rx_enable,

    input         tx_clk,
    output [11:0] txd,
    output        txiqsel,
    output        tx_enable,

    // Low speed buses
    input         sda_in,
    input         scl_in,
    output        sda_out_oe,       // 1: the FPGA pulls the line low
    output        scl_out_oe,

    output        spi_mosi,
    input         spi_miso,
    output        spi_sclk,
    output        spi_sen,

    input         uart_rxd,
    output        uart_txd,

    output [3:0]  flash_dout,
    input  [3:0]  flash_din,
    output [3:0]  flash_ndrive,
    output        flash_ncs,
    output        flash_sck,

    // Board control
    output        lms_rst_n,
    output        rxmix_en,
    output        txsw,
    output        rxsw,
    output        dcen,
    output        led,
    output        enable_osc,

    // USB 2.0 ULPI PHY (USB3320)
    input         usb_mode,         // startup mode strap: 1 USB, 0 PCIe
    input         usb_phy_clk,      // 60 MHz from the PHY
    input         usb_phy_dir,
    input         usb_phy_nxt,
    output        usb_phy_stp,
    output [7:0]  usb_phy_do,
    input  [7:0]  usb_phy_di,
    output        usb_phy_doe,
    output        usb_phy_nrst,

    input  [31:0] usr_access2,      // bitstream build timestamp
    output [17:0] user_gpio_oe,
    output [17:0] user_gpio_out,
    input  [17:0] user_gpio_in,

    // MIPI RFFE. SCLK and SDATA of buses 0..2 are alternative functions of
    // user_gpio: 11 SCLK, 12 SDATA0, 1 SDATA1, 10 SDATA2
    output        rffe_mode_active, // 1: the host has given these pins to RFFE
    input         rffe_sdata3_in,
    output        rffe_sdata3_out,
    output        rffe_sdata3_oe    // 1: the FPGA drives SDATA3
);

localparam USE_EXT_RXFE = 1'b1;
localparam USE_EXT_TXFE = 1'b1;

`ifndef FE_TX_IPCORE
localparam FE_TX_IPCORE_EXT = 1'b0;
`else
localparam FE_TX_IPCORE_EXT = 1'b1;
`endif

wire [5:0] dcp_cfg_id = { 3'h0, FE_TX_IPCORE_EXT, USE_EXT_RXFE, USE_EXT_TXFE };

app_usdr_pcie #(
    .MASTER_BUS_SPEED(125_000_000),
    .I2C_SPEED(100_000),
    .USB2_PRESENT(1'b1),
    .USE_EXT_RXFE(USE_EXT_RXFE),
    .USE_EXT_TXFE(USE_EXT_TXFE),
    .TX_EX_CORE(FE_TX_IPCORE_EXT)
) app (
    .gclk_dsp(clk_dsp),
    .gclk_master(clk_master),
    .reset(reset),

    .s_axis_rx_tdata(pcie_rx_tdata),
    .s_axis_rx_tkeep(pcie_rx_tkeep),
    .s_axis_rx_tlast(pcie_rx_tlast),
    .s_axis_rx_tvalid(pcie_rx_tvalid),
    .s_axis_rx_tready(pcie_rx_tready),
    .pcie_rx_bar_hit({6'h00, pcie_rx_bar0_hit}),

    .m_axis_tx_tready(pcie_tx_tready),
    .m_axis_tx_tdata(pcie_tx_tdata),
    .m_axis_tx_tkeep(pcie_tx_tkeep),
    .m_axis_tx_tlast(pcie_tx_tlast),
    .m_axis_tx_tvalid(pcie_tx_tvalid),
    .pcie7s_tx_buf_av(6'd32),

    .cfg_completer_id(cfg_completer_id),
    .cfg_max_payload_size(cfg_max_payload_size),
    .cfg_max_read_req_size(cfg_max_read_req_size),

    .cfg_interrupt_msienable(cfg_interrupt_msienable),
    .cfg_interrupt_rdy(cfg_interrupt_rdy),
    .cfg_interrupt(cfg_interrupt),
    .cfg_interrupt_assert(),
    .cfg_interrupt_di(cfg_interrupt_di),
    .legacy_interrupt_disabled(1'b0),
    .cfg_interrupt_mmenable(cfg_interrupt_mmenable),
    .cfg_pciecap_interrupt_msgnum(),
    .cfg_interrupt_stat(),

    .hwcfg_port({ 1'b1, usb_mode, dcp_cfg_id, DEVICE_ID, DEVICE_REVISION, 8'h00 }),

    .rxclk_f_clk(rx_clk),
    .rxd_iob_data(rxd),
    .rxd_iob_iqsel(rxiqsel),
    .rxd_enable(rx_enable),

    .txclk_m_clk(tx_clk),
    .txd_iob_data(txd),
    .txd_iob_iqsel(txiqsel),
    .txd_enable(tx_enable),
    .txd_clk_fwd(),

    .sda_in(sda_in),
    .scl_in(scl_in),
    .sda_out_eo(sda_out_oe),
    .scl_out_eo(scl_out_oe),

    .spi_mosi(spi_mosi),
    .spi_miso(spi_miso),
    .spi_sclk(spi_sclk),
    .spi_sen(spi_sen),

    .uart_rxd(uart_rxd),
    .uart_txd(uart_txd),

    .flash_dout(flash_dout),
    .flash_din(flash_din),
    .flash_ndrive(flash_ndrive),
    .flash_ncs(flash_ncs),
    .flash_sck(flash_sck),
    .flash_cclk(1'b0),

    .igpo_lms_rst_n(lms_rst_n),
    .igpo_rxmix_en(rxmix_en),
    .igpo_txsw(txsw),
    .igpo_rxsw(rxsw),
    .igpo_dcen(dcen),
    .igpo_led(led),

    .igpi_usr_access2_data(usr_access2),

    .user_gpio_oe(user_gpio_oe),
    .user_gpio_out(user_gpio_out),
    .user_gpio_in(user_gpio_in),

    // RFFE_SDATA3 shares the board_rev[1] pin on the board; the strap is not
    // modelled here, the pin is SDATA3 only. Buses 0..2 are on user_gpio.
    .rffe_mode_active(rffe_mode_active),
    .rffe_sdata3_in(rffe_sdata3_in),
    .rffe_sdata3_out(rffe_sdata3_out),
    .rffe_sdata3_out_eo(rffe_sdata3_oe),

    .enable_osc(enable_osc),

    // In USB mode the resets come from the startup sequencer of the top
    // level; here the board reset stands in for all of them.
    .usb2_altrst_valid(usb_mode),
    .usb2_altrst_logicrst(reset),
    .usb2_altrst_phynrst(~reset),

    .usb2_phy_clk(usb_phy_clk),
    .usb2_phy_nrst(usb_phy_nrst),
    .usb2_phy_dir(usb_phy_dir),
    .usb2_phy_nxt(usb_phy_nxt),
    .usb2_phy_stp(usb_phy_stp),
    .usb2_phy_do(usb_phy_do),
    .usb2_phy_di(usb_phy_di),
    .usb2_phy_doe(usb_phy_doe)
);

endmodule
