// SPDX-License-Identifier: CERN-OHL-P
//
// Simulation top of the xSDR board: app_xsdr with the parameters of
// hw/xsdr/xsdr_r3_top.v / ssdrpro_common_top.v (7-Series PCIe, 64 bit),
// without the PCIe hard core, clocking and the LML PHY. The simulation
// daemon drives the PCIe user interface with TLPs, takes the place of the
// LML PHY (sample ports and PHY configuration ports) and models the chips
// behind the SPI, I2C and UART pins.
//
// usb_mode = 1 is the USB startup mode of the board (no PCIe link at power
// on): the application is reached through the ULPI PHY, which the daemon
// models together with the USB host.

module vsim_xsdr #(
    parameter [7:0] DEVICE_ID       = 8'h30,
    parameter [7:0] DEVICE_REVISION = 8'd1,
    // { USE_SPLIT_PHASE, RX_LML2, MODE_TX_MMCM, MODE_RX_MMCM,
    //   FE_TX_IPCORE_EXT, HAS_DUC_DDC, USE_SPLIT_PHASE, SINGLE_MMCM } of ssdrpro_common_top.v
    parameter [7:0] PHY_CONFIG_ID   = 8'h2d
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

    // LMS7002M samples as the LML PHY delivers them: {BQ, BI, AQ, AI}
    input         rx_clk,
    input         rx_phy_rst,
    input  [47:0] rxd,
    input         rxd_valid,
    output        rx_enable,

    input         tx_clk,
    input         tx_phy_rst,
    output [47:0] txd,
    output        txd_valid,
    output        tx_enable,

    // PHY configuration ports: 0 = RX PHY, 1 = TX PHY
    output        phy_cfg_rst,
    output [1:0]  phy_cfg_wvalid,
    input  [1:0]  phy_cfg_wready,
    output [31:0] phy_cfg_wdata,
    input  [1:0]  phy_cfg_rvalid,
    output [1:0]  phy_cfg_rready,
    input  [63:0] phy_cfg_rdata,

    // Low speed buses
    input  [1:0]  sda_in,
    input  [1:0]  scl_in,
    output [1:0]  sda_out_oe,       // 1: the FPGA pulls the line low
    output [1:0]  scl_out_oe,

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
    output        lms_core_ldo_en,
    output        lms_rxen,
    output        lms_txen,
    output        lms_reset,
    output        en_tcxo,
    output        ext_clk,
    output        en_gps,
    output        iovcc_sel,
    output        en_smsigio,
    output        txsw,
    output [1:0]  rxsw,
    output        ldoen,
    output        led,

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
    output        usb_clk_en,

    input  [31:0] usr_access2,      // bitstream build timestamp
    output [17:0] user_gpio_oe,
    output [17:0] user_gpio_out,
    input  [17:0] user_gpio_in
);

`ifndef FE_TX_IPCORE
localparam [0:0] FE_TX_IPCORE_EXT = 1'b0;
`else
localparam [0:0] FE_TX_IPCORE_EXT = 1'b1;
`endif

localparam C_DATA_WIDTH = 64;
localparam KEEP_WIDTH   = C_DATA_WIDTH / 32;

// 7-Series RQ/CC and RC/CQ multiplexing, as in ssdrpro_common_top.v
wire [63:0] s_axis_cc_tdata, s_axis_rq_tdata;
wire [1:0]  s_axis_cc_tkeep, s_axis_rq_tkeep;
wire        s_axis_cc_tlast, s_axis_rq_tlast;
wire        s_axis_cc_tvalid, s_axis_rq_tvalid;
wire        s_axis_cc_tready, s_axis_rq_tready;
wire        m_axis_cq_tready, m_axis_rc_tready;

axis_mux #(.DATA_WIDTH(C_DATA_WIDTH), .KEEP_WIDTH(KEEP_WIDTH), .PORTS(2)) axis_cc_rq_mux (
    .clk(clk_master),
    .rst(reset),

    .m_axis_tready(pcie_tx_tready),
    .m_axis_tdata(pcie_tx_tdata),
    .m_axis_tkeep(pcie_tx_tkeep),
    .m_axis_tlast(pcie_tx_tlast),
    .m_axis_tvalid(pcie_tx_tvalid),

    .sn_axis_tready({ s_axis_rq_tready, s_axis_cc_tready }),
    .sn_axis_tdata( { s_axis_rq_tdata,  s_axis_cc_tdata }),
    .sn_axis_tkeep( { s_axis_rq_tkeep,  s_axis_cc_tkeep }),
    .sn_axis_tlast( { s_axis_rq_tlast,  s_axis_cc_tlast }),
    .sn_axis_tvalid({ s_axis_rq_tvalid, s_axis_cc_tvalid })
);

wire cq_sel = pcie_rx_bar0_hit;
assign pcie_rx_tready = cq_sel ? m_axis_cq_tready : m_axis_rc_tready;

app_xsdr #(
    .MASTER_BUS_SPEED(125_000_000),
    .I2C_SPEED(100_000),
    .HAS_LMS8(1'b0),
    .EGPIO_ALT_MODE1(1'b0),
    .USE_EXT_DAC_CLK(1'b0),
    .ULTRA_SCALE(0),
    .ULTRA_SCALE_CLI_TAG(1),
    .HAS_DUC_DDC(1),
    .C_DATA_WIDTH(C_DATA_WIDTH),
    .TX_EX_CORE(FE_TX_IPCORE_EXT)
) app (
    .gclk_dsp(clk_dsp),
    .gclk_master(clk_master),
    .reset(reset),

    .s_axis_cc_tdata(s_axis_cc_tdata),
    .s_axis_cc_tkeep(s_axis_cc_tkeep),
    .s_axis_cc_tlast(s_axis_cc_tlast),
    .s_axis_cc_tvalid(s_axis_cc_tvalid),
    .s_axis_cc_tuser(),
    .s_axis_cc_tready(s_axis_cc_tready),

    .s_axis_rq_tdata(s_axis_rq_tdata),
    .s_axis_rq_tkeep(s_axis_rq_tkeep),
    .s_axis_rq_tlast(s_axis_rq_tlast),
    .s_axis_rq_tvalid(s_axis_rq_tvalid),
    .s_axis_rq_tuser(),
    .s_axis_rq_tready(s_axis_rq_tready),

    .m_axis_cq_tdata(pcie_rx_tdata),
    .m_axis_cq_tkeep(pcie_rx_tkeep),
    .m_axis_cq_tlast(pcie_rx_tlast),
    .m_axis_cq_tvalid(pcie_rx_tvalid && cq_sel),
    .m_axis_cq_tuser(88'h0),
    .m_axis_cq_tready(m_axis_cq_tready),

    .m_axis_rc_tdata(pcie_rx_tdata),
    .m_axis_rc_tkeep(pcie_rx_tkeep),
    .m_axis_rc_tlast(pcie_rx_tlast),
    .m_axis_rc_tvalid(pcie_rx_tvalid && !cq_sel),
    .m_axis_rc_tuser(75'h0),
    .m_axis_rc_tready(m_axis_rc_tready),

    .pcie7s_tx_buf_av(6'd32),
    .pcieus_rq_seq_num0(6'h0),
    .pcieus_rq_seq_num_vld0(1'b0),
    .pcieus_rq_seq_num1(6'h0),
    .pcieus_rq_seq_num_vld1(1'b0),
    .pcie_tfc_nph_av(4'hf),
    .pcie_tfc_npd_av(4'hf),
    .pcie_rq_tag0(8'h0),
    .pcie_rq_tag_vld0(1'b0),
    .pcie_rq_tag1(8'h0),
    .pcie_rq_tag_vld1(1'b0),
    .pcie_rq_tag_av(4'hf),
    .cfg_fc_ph(8'hff),
    .cfg_fc_pd(12'hfff),

    .cfg_completer_id(cfg_completer_id),
    .cfg_max_payload_size(cfg_max_payload_size),
    .cfg_max_read_req_size(cfg_max_read_req_size),

    .cfg_interrupt_msienable(cfg_interrupt_msienable),
    .cfg_interrupt_rdy(cfg_interrupt_rdy),
    .cfg_interrupt(cfg_interrupt),
    .cfg_interrupt_di(cfg_interrupt_di),
    .cfg_interrupt_mmenable(cfg_interrupt_mmenable),

    .hwcfg_port({ 1'b1, usb_mode, 1'b0, 5'h0, DEVICE_ID, DEVICE_REVISION, PHY_CONFIG_ID }),

    .rxclk_f_clk(rx_clk),
    .rxd_rst_gclk(rx_phy_rst),
    .rxd_demux_data(rxd),
    .rxd_demux_valid(rxd_valid),
    .rxd_enable(rx_enable),

    .txclk_m_clk(tx_clk),
    .txd_rst_gclk(tx_phy_rst),
    .txd_demux_data(txd),
    .txd_demux_valid(txd_valid),
    .txd_enable(tx_enable),

    .cfg_port_clk(),
    .cfg_port_rst(phy_cfg_rst),
    .cfg_port_wvalid(phy_cfg_wvalid),
    .cfg_port_wready(phy_cfg_wready),
    .cfg_port_wdata(phy_cfg_wdata),
    .cfg_port_rvalid(phy_cfg_rvalid),
    .cfg_port_rready(phy_cfg_rready),
    .cfg_port_rdata(phy_cfg_rdata),

    .sda_in(sda_in),
    .scl_in(scl_in),
    .sda_out_eo(sda_out_oe),
    .scl_out_eo(scl_out_oe),
    .second_i2c_sec(1'b0),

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

    .igpo_lms_core_ldo_en(lms_core_ldo_en),
    .igpo_lms_rxen(lms_rxen),
    .igpo_lms_txen(lms_txen),
    .igpo_lms_reset(lms_reset),
    .igpo_lms_einit(),

    .igpo_en_tcxo(en_tcxo),
    .igpo_ext_clk(ext_clk),
    .igpo_en_gps(en_gps),
    .igpo_iovcc_sel(iovcc_sel),
    .igpo_en_smsigio(en_smsigio),
    .igpo_txsw(txsw),
    .igpo_rxsw(rxsw),

    .igpo_usb_clk_en(usb_clk_en),
    .igpo_ldoen(ldoen),
    .igpo_phydly(),

    .igpo_delay_reset(),
    .led_front(led),
    .igpi_delay_ready(1'b1),

    .igpi_usr_access2_data(usr_access2),

    .user_gpio_oe(user_gpio_oe),
    .user_gpio_out(user_gpio_out),
    .user_gpio_in(user_gpio_in),

    .lms8_sen(),
    .lms8_reset_n(),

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
