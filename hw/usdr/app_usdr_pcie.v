// SPDX-License-Identifier: CERN-OHL-P
//
// Copyright 2022-2024 Wavelet Lab
//
//
module app_usdr_pcie #(
    parameter MASTER_BUS_SPEED = 125_000_000,
    parameter I2C_SPEED = 400_000,
    parameter I2C_CLOCK_STRETCHING = 1'b0,
    parameter USB2_PRESENT = 1'b1,
    parameter USDR_PID     = 16'h1001,
    parameter USE_EXT_RXFE = 1'b0,
    parameter USE_EXT_TXFE = 1'b0,
    parameter [0:0] TX_EX_CORE = 1'b0,
    parameter RFFE_PRESENT = 1'b1
)(
    // Global clock domains for the device
    input          gclk_dsp,
    input          gclk_master,

    ////////////////////////////////////////////////////////////////////////////
    // PCIe interface (to PCIe hard core)
    input          reset,

    input [63:0]   s_axis_rx_tdata,
    input [1:0]    s_axis_rx_tkeep,
    input          s_axis_rx_tlast,
    input          s_axis_rx_tvalid,
    output         s_axis_rx_tready,
    input  [6:0]   pcie_rx_bar_hit,

    output [63:0]  m_axis_tx_tdata,
    output [1:0]   m_axis_tx_tkeep,
    output         m_axis_tx_tlast,
    output         m_axis_tx_tvalid,
    input          m_axis_tx_tready,
    input [5:0]    pcie7s_tx_buf_av,

    // pci configuration
    input [15:0]   cfg_completer_id,
    input [2:0]    cfg_max_payload_size,
    input [2:0]    cfg_max_read_req_size,

    // pci interrupts (legacy + MSI)
    input          cfg_interrupt_msienable,
    input          cfg_interrupt_rdy,
    output         cfg_interrupt,
    output         cfg_interrupt_assert,
    output [7:0]   cfg_interrupt_di,
    input          legacy_interrupt_disabled,
    input [2:0]    cfg_interrupt_mmenable,
    output [4:0]   cfg_pciecap_interrupt_msgnum,
    output         cfg_interrupt_stat,


    ////////////////////////////////////////////////////////////////////////////
    // LMS6 input samples IQ demuxed
    input [31:0]   hwcfg_port,

    input          rxclk_f_clk,
    input [11:0]   rxd_iob_data,
    input          rxd_iob_iqsel,
    output         rxd_enable,

    // LMS6 output samples IQ demuxed
    input          txclk_m_clk,
    output [11:0]  txd_iob_data,
    output         txd_iob_iqsel,
    output         txd_enable,
    output         txd_clk_fwd,

    // I2C bus
    input  [0:0]   sda_in,
    input  [0:0]   scl_in,
    output [0:0]   sda_out_eo,
    output [0:0]   scl_out_eo,

    // SPI bus
    output [0:0]   spi_mosi,
    input  [0:0]   spi_miso,
    output [0:0]   spi_sclk,
    output [0:0]   spi_sen,

    // UART bus
    input  [0:0]   uart_rxd,
    output [0:0]   uart_txd,

    // QSPI bus
    output [3:0]   flash_dout,
    input  [3:0]   flash_din,
    output [3:0]   flash_ndrive,
    output         flash_ncs,
    output         flash_sck,
    input          flash_cclk,

    // GPIOs
    output         igpo_lms_rst_n,
    output         igpo_rxmix_en,
    output         igpo_txsw,
    output         igpo_rxsw,
    output         igpo_dcen,
    output         igpo_led,

    input [31:0]   igpi_usr_access2_data,

    output [17:0]  user_gpio_oe,
    output [17:0]  user_gpio_out,
    input  [17:0]  user_gpio_in,

    // MIPI RFFE. SCLK and SDATA of buses 0..2 are alternative functions of
    // user_gpio (see the GPIO functions below). SDATA of bus 3 has no GPIO:
    // the top module owns its pin and should drive it only while
    // rffe_sdata3_out_eo is set; rffe_mode_active tells that the pins
    // belong to RFFE.
    output         rffe_mode_active,
    input          rffe_sdata3_in,
    output         rffe_sdata3_out,
    output         rffe_sdata3_out_eo,

    output         enable_osc,

    // USB2 ULPI interface
    input        usb2_altrst_valid,
    input        usb2_altrst_logicrst,
    input        usb2_altrst_phynrst,

    input        usb2_phy_clk,
    output       usb2_phy_nrst,
    input        usb2_phy_dir,
    input        usb2_phy_nxt,
    output       usb2_phy_stp,
    output [7:0] usb2_phy_do,
    input  [7:0] usb2_phy_di,
    output       usb2_phy_doe
);

`define USDR_RX_CHAIN_EX
`define USDR_TX_CHAIN_EX

localparam L_CHANS = 2;

wire   usb_bus_reset;

`include "../axi_helpers.vh"
////////////////////////////////////////////////////////////////////////////////
// BOARD CONFIGURATION

localparam IGPO_COUNT        = 20;
localparam IGPI_COUNT        = 28;

localparam IGPO_LMS_RST      = 0;
localparam IGPO_RXMIX_EN     = 1;
localparam IGPO_TXSW         = 2;
localparam IGPO_RXSW         = 3;

localparam IGPO_DSPCHAIN_RX_PRG = 4;
localparam IGPO_DSPCHAIN_RX_RST = 5;

localparam IGPO_USB2_CFG        = 6;
localparam IGPO_BOOSTER         = 7;
localparam IGPO_LED             = 8;
localparam IGPO_DCCORR          = 9;
localparam IGPO_DSP_RX_CTRL     = 10;
localparam IGPO_ATTN_CTRL       = 11; // [7] override enable, [1] txsw, [0] rxsw
localparam IGPO_TXPAFE_CTRL     = 12; // [7] override enable, [2] gpled[1], [1] gpio[4], [0] gpio[13]
localparam IGPO_RFFE_CTRL       = 13; // [0] swap the RFFE_SCLK and RFFE_SDATA2 pins

localparam IGPO_CLKMEAS         = 16;
localparam IGPO_ENABLE_OSC      = 17;

localparam IGPO_DSPCHAIN_TX_PRG = 18;
localparam IGPO_DSPCHAIN_TX_RST = 19;



localparam IGPI_USR_ACCESS2  = 0;
localparam IGPI_CORE_CONF1   = 4;
localparam IGPI_CORE_CONF2   = 8;
localparam IGPI_HWID         = 12;

localparam IGPI_DC_CORR_VAL  = 20;
localparam IGPI_CLK1PPS      = 24;


wire [IGPO_COUNT * 8 - 1:0] intgpo;
wire [IGPO_COUNT - 1:0]     igpo_s;
wire [IGPI_COUNT * 8 - 1:0] intgpi;


assign intgpi[IGPI_USR_ACCESS2 * 8 + 31 : IGPI_USR_ACCESS2 * 8 + 0] = igpi_usr_access2_data;
assign intgpi[IGPI_HWID * 8 + 31        : IGPI_HWID * 8 + 0]        = hwcfg_port;

wire      igp_rst;
wire      igp_clk = gclk_master;
synchronizer  #(.INIT(1), .ASYNC_RESET(1)) usb_bus_igp_reg  (
    .clk(igp_clk),
    .rst(USB2_PRESENT && usb2_altrst_valid ? usb_bus_reset : 1'b0),
    .a_in(reset),
    .s_out(igp_rst)
);

////////////////////////////////////////////////////////////////////////////////
wire      clk_dsp = gclk_dsp;

////////////////////////////////////////////////////////////////////////////////

assign igpo_lms_rst_n  = intgpo[IGPO_LMS_RST * 8 + 0];
assign igpo_rxmix_en   = intgpo[IGPO_RXMIX_EN * 8 + 0];
// IGPO_ATTN_CTRL[7] set: txsw/rxsw are taken from IGPO_ATTN_CTRL[1]/[0]
// instead of IGPO_TXSW[0]/IGPO_RXSW[0]
wire   igpo_attn_ovr   = intgpo[IGPO_ATTN_CTRL * 8 + 7];
assign igpo_txsw       = igpo_attn_ovr ? intgpo[IGPO_ATTN_CTRL * 8 + 1] : intgpo[IGPO_TXSW * 8 + 0];
assign igpo_rxsw       = igpo_attn_ovr ? intgpo[IGPO_ATTN_CTRL * 8 + 0] : intgpo[IGPO_RXSW * 8 + 0];
assign igpo_dcen       = intgpo[IGPO_BOOSTER * 8 + 0];
assign igpo_led        = intgpo[IGPO_LED * 8 + 0];
assign enable_osc      = intgpo[IGPO_ENABLE_OSC * 8 + 0];

wire   igpdspcfg_rst   = intgpo[IGPO_DSP_RX_CTRL * 8 + 0];

////////////////////////////////////////////////////////////////////////////////
// LMS IF
wire [31:0]         cfg_wdata;

wire                cfg_tx_wvalid;
wire                cfg_tx_wready;
wire [31:0]         cfg_tx_wdata = cfg_wdata;
wire                cfg_tx_rvalid;
wire                cfg_tx_rready;
wire [31:0]         cfg_tx_rdata;

wire [32 * L_CHANS - 1:0] dac_fifo_data;
wire                      dac_fifo_valid;
wire                      dac_fifo_ready;
wire                      dac_fifo_clk;
wire                      dac_rst_ext;
generate
if (USE_EXT_TXFE) begin

`ifdef USDR_TX_CHAIN_EX
    usdr_tx_chain_ex #( .L_TX_CHANS(L_CHANS) ) tx_chain (
`else
    usdr_tx_chain #( .L_TX_CHANS(L_CHANS) ) tx_chain (
`endif
        .o_clk(txclk_m_clk),
        .o_data(txd_iob_data),
        .o_sel(txd_iob_iqsel),
        .o_clk_fwd(txd_clk_fwd),

        .i_clk(dac_fifo_clk),
        .i_data(dac_fifo_data),
        .i_valid(dac_fifo_valid),
        .i_ready(dac_fifo_ready),
        .i_rst(dac_rst_ext),
        .i_enable(txd_enable),

        // Configuration DDC
        .cfg_clk(igp_clk),
        .cfg_rst(igp_rst),

        .cfg_wvalid(cfg_tx_wvalid),
        .cfg_wready(cfg_tx_wready),
        .cfg_wdata(cfg_tx_wdata),

        .cfg_rvalid(cfg_tx_rvalid),
        .cfg_rready(cfg_tx_rready),
        .cfg_rdata(cfg_tx_rdata),

        .cfg_tx_rst()
    );

end else begin
    assign cfg_tx_wready = 1'b1;
    assign cfg_tx_rvalid = 1'b1;

    reg [11:0]  txd_iob_data_s;
    reg         txd_iob_iqsel_s;
    assign txd_iob_data   = txd_iob_data_s;
    assign txd_iob_iqsel  = txd_iob_iqsel_s;
    assign dac_fifo_ready = txd_iob_iqsel_s;
    assign dac_fifo_clk = txclk_m_clk;

    always @(posedge txclk_m_clk) begin
        if (~txd_enable) begin
            txd_iob_data_s  <= 0;
            txd_iob_iqsel_s <= 0;
        end else begin
            if (dac_fifo_valid) begin
                txd_iob_iqsel_s <= ~txd_iob_iqsel_s;
                txd_iob_data_s  <= (txd_iob_iqsel_s) ? dac_fifo_data[31:20] : dac_fifo_data[15:4];
            end
        end
    end
end
endgenerate

////////////////////////////////////////////////////////////////////////////////


wire                cfg_rx_wvalid;
wire                cfg_rx_wready;
wire [31:0]         cfg_rx_wdata = cfg_wdata;
wire                cfg_rx_rvalid;
wire                cfg_rx_rready;
wire [31:0]         cfg_rx_rdata;


////////////////////////////////////////////////////////////////////////////////
// LMS IF
// DSP RX

wire                      fir_adc_clk;
wire                      fir_adc_rst;

wire [32 * L_CHANS - 1:0] dsp_data;
wire                      dsp_valid;
wire                      dsp_ready;

wire                      igp_rx_stream_rst_opt;
wire                      rx_streaming;

generate
if (USE_EXT_RXFE) begin
`ifdef USDR_RX_CHAIN_EX
    usdr_rx_chain_ex #( .L_RX_CHANS(L_CHANS) ) rx_chain (
`else
    usdr_rx_chain #( .L_RX_CHANS(L_CHANS) ) rx_chain (
`endif
        .i_clk(rxclk_f_clk),
        .i_data(rxd_iob_data),
        .i_sel(rxd_iob_iqsel),

        .o_clk(fir_adc_clk),
        .o_data(dsp_data),
        .o_valid(dsp_valid),
        .o_ready(dsp_ready),
        .o_rst(fir_adc_rst),

        // Configuration DDC
        .cfg_clk(igp_clk),
        .cfg_rst(igp_rst),

        .cfg_wvalid(cfg_rx_wvalid),
        .cfg_wready(cfg_rx_wready),
        .cfg_wdata(cfg_rx_wdata),

        .cfg_rvalid(cfg_rx_rvalid),
        .cfg_rready(cfg_rx_rready),
        .cfg_rdata(cfg_rx_rdata),

        .cfg_rx_rst(igp_rx_stream_rst_opt)
    );
end else begin
assign cfg_rx_wready = 1'b1;
assign cfg_rx_rvalid = 1'b1;

reg [31:0] iob_d;
assign cfg_rx_rdata = iob_d;

wire       rxclk_stream_rst;
wire       dsp_strem_rst;
wire       igp_stream_rst;

reg [23:0] rxd_demux_data;
reg        rxd_demux_valid;

always @(posedge rxclk_f_clk) begin
  if (rxclk_stream_rst) begin
    rxd_demux_valid <= 1'b0;

    iob_d <= 0;
  end else begin
    iob_d <= { iob_d, rxd_iob_iqsel };

    if (rxd_iob_iqsel) begin
      rxd_demux_data[23:12] <= rxd_iob_data;
      rxd_demux_valid       <= 1'b1;
    end else begin
      rxd_demux_data[11:0]  <= rxd_iob_data;
      rxd_demux_valid       <= 1'b0;
    end
  end
end


// RX cross clock chain  (reset -- source rx_streaming)
// rxclk_f_clk        =>   fir_adc_clk       =>      igp_clk
// rxclk_stream_rst   <=   fir_adc_rst       <=      igp_rx_stream_rst

// TODO: 0 - use global DSP clock for FIRBOX, 1 - use ADC clock to sligtly relax timings
localparam FIR_ADC_CLOCK = 1'b1;

reg          igp_rx_stream_rst;         // Resets DSP to IGP output data FIFO and enables incoming data on IGP clk (master)
wire         clk_dsp_demux_reset;       // Resets DSP to IGP output data FIFO and enables incoming data on DSP clk (master)
reg          igp_dsp_cfg_rst;           // Resets FIR CFG load FIFO on IGP clk (master)
wire         fir_adc_clk_dsp_uload_rst; // Resets FIR CFG load FIFO on ADC clk (slave)

assign         fir_adc_clk = (FIR_ADC_CLOCK) ? rxclk_f_clk      : clk_dsp;
assign         fir_adc_rst = (FIR_ADC_CLOCK) ? rxclk_stream_rst : clk_dsp_demux_reset;

wire [7:0] cfg_dspchain_prg_data  = intgpo[IGPO_DSPCHAIN_RX_PRG*8 + 7 : IGPO_DSPCHAIN_RX_PRG*8 + 0];
wire       cfg_dspchain_prg_valid = igpo_s[IGPO_DSPCHAIN_RX_PRG];

wire       dsp_dspchain_prg_valid;
wire [7:0] dsp_dspchain_prg_data;

axis_cc_fifo #(
    .WIDTH(8),
    .DEEP_BITS(3)
) igpdspcfg_fifo (
    .rx_clk(igp_clk),
    .rx_rst(igp_dsp_cfg_rst),

    .s_rx_tdata(cfg_dspchain_prg_data),
    .s_rx_tvalid(cfg_dspchain_prg_valid),
    .s_rx_tready(),

    .tx_clk(fir_adc_clk),
    .tx_rst(fir_adc_clk_dsp_uload_rst),

    .m_tx_tdata(dsp_dspchain_prg_data),
    .m_tx_tvalid(dsp_dspchain_prg_valid),
    .m_tx_tready(1'b1)
);
// = 1'b1;



always @(posedge igp_clk) begin
    if (igp_rst) begin
        igp_dsp_cfg_rst <= 1'b1;
    end else begin
        igp_dsp_cfg_rst <= intgpo[8 * IGPO_DSPCHAIN_RX_RST + 0 : 8 * IGPO_DSPCHAIN_RX_RST + 0];
    end
end

always @(posedge igp_clk) begin
    igp_rx_stream_rst <= intgpo[8 * IGPO_DSPCHAIN_RX_RST + 1 : 8 * IGPO_DSPCHAIN_RX_RST + 1] || ~rx_streaming;
end

synchronizer  #(.INIT(1)) dsp_uload_rst_sync  (.clk(fir_adc_clk),   .rst(1'b0), .a_in(igp_dsp_cfg_rst),   .s_out(fir_adc_clk_dsp_uload_rst));
synchronizer  #(.INIT(1)) fe_rxclk_f_rst_sync (.clk(rxclk_f_clk),   .rst(1'b0), .a_in(igp_rx_stream_rst), .s_out(rxclk_stream_rst));
// TO DSP clock if clk_dsp is used
synchronizer  #(.INIT(1)) dsp_reset_reg       (.clk(clk_dsp),       .rst(1'b0), .a_in(igp_rx_stream_rst), .s_out(clk_dsp_demux_reset));

rx_dsp_chain #(
    .ADC_WIDTH(12),
    .CFG_WIDTH(8),
    .STAGES(8),
    .DC_CORR(1),
    .CORDIC(0),
    .FIR_ADC_CLOCK(FIR_ADC_CLOCK)
) dsp_chain (
    .adc_clk(rxclk_f_clk),
    .adc_rst(rxclk_stream_rst),
    .adc_data(rxd_demux_data),
    .adc_valid(rxd_demux_valid),
    .adc_dsp_cordic_phase(0),

    .adc_dc_corr_en(intgpo[IGPO_DCCORR * 8 + 0]),
    .adc_dc_corr_vals(intgpi[IGPI_DC_CORR_VAL * 8 + 31 : IGPI_DC_CORR_VAL * 8 + 0]),

    .dsp_clk(fir_adc_clk),
    .dsp_rst(fir_adc_rst),
    .dsp_data(dsp_data),
    .dsp_valid(dsp_valid),
    .dsp_ready(dsp_ready),
    .dsp_cfg_valid(dsp_dspchain_prg_valid),
    .dsp_cfg_data(dsp_dspchain_prg_data[7:0])
);

assign igp_rx_stream_rst_opt = igp_rx_stream_rst;

end
endgenerate

wire [L_CHANS * 32 - 1:0] adc_fifo_data;
wire                      adc_fifo_valid;
wire                      adc_fifo_ready;

axis_cc_fifo #(
    .WIDTH(16 * 2 * L_CHANS),
    .DEEP_BITS(3)
) dsc_to_usrclk_fifo (
    .rx_clk(fir_adc_clk),
    .rx_rst(fir_adc_rst),

    .s_rx_tdata( dsp_data ),
    .s_rx_tvalid( dsp_valid ),
    .s_rx_tready( dsp_ready ),

    .tx_clk(igp_clk),
    .tx_rst(igp_rx_stream_rst_opt),

    .m_tx_tdata(adc_fifo_data),
    .m_tx_tvalid(adc_fifo_valid),
    .m_tx_tready(adc_fifo_ready)
);



wire [14:0]  egpio_data_out;
wire [14:0]  egpio_data_oe;
wire [14:0]  egpio_data_in;
wire [14:0]  egpio_altf0_active;
wire [14:0]  egpio_alt0_in;
wire [14:0]  egpio_alt0_out;
wire [14:0]  egpio_alt0_out_oe;

wire         alt_i2c_scl_out_oe;
wire         alt_i2c_sda_out_oe;
wire         alt_i2c_sda_in;
wire         alt_i2c_scl_in;

wire         sel_uart_rxd;
wire         sel_uart_txd;

localparam   RFFE_BUS_COUNT = 4;
wire                      rffe_sclk;
wire [RFFE_BUS_COUNT-1:0] rffe_sdata_in;
wire [RFFE_BUS_COUNT-1:0] rffe_sdata_out;
wire [RFFE_BUS_COUNT-1:0] rffe_sdata_out_eo;

wire         pps_on_in;
wire         sysref_gen;

wire [31:0]  cntr_txclk_m_clk;
wire [31:0]  cntr_rxclk_f_clk;

// 7-series RQ/CC RC/CQ multiplexing
localparam C_DATA_WIDTH = 64;
localparam KEEP_WIDTH   = C_DATA_WIDTH / 32;
`DEFINE_AXIS_RVDLKU_PORT(s_axis_cc_t, C_DATA_WIDTH, KEEP_WIDTH, 1);
`DEFINE_AXIS_RVDLKU_PORT(s_axis_rq_t, C_DATA_WIDTH, KEEP_WIDTH, 1);
`DEFINE_AXIS_RVDLKU_PORT(m_axis_cq_t, C_DATA_WIDTH, KEEP_WIDTH, 1);
`DEFINE_AXIS_RVDLKU_PORT(m_axis_rc_t, C_DATA_WIDTH, KEEP_WIDTH, 1);

axis_mux #(.DATA_WIDTH(C_DATA_WIDTH), .KEEP_WIDTH(KEEP_WIDTH), .PORTS(2)) axis_cc_rq_mux(
    .clk(igp_clk),
    .rst(igp_rst),

    `AXIS_RVDLK_PORT_CONN(m_axis_t, m_axis_tx_t),

    .sn_axis_tready({ s_axis_rq_tready, s_axis_cc_tready }),
    .sn_axis_tdata( { s_axis_rq_tdata,  s_axis_cc_tdata }),
    .sn_axis_tkeep( { s_axis_rq_tkeep,  s_axis_cc_tkeep }),
    .sn_axis_tlast( { s_axis_rq_tlast,  s_axis_cc_tlast }),
    .sn_axis_tvalid({ s_axis_rq_tvalid, s_axis_cc_tvalid })
);

wire cq_sel = (pcie_rx_bar_hit[0]); // != 7'h00);

assign m_axis_cq_tdata  = s_axis_rx_tdata;
assign m_axis_cq_tkeep  = s_axis_rx_tkeep;
assign m_axis_cq_tlast  = s_axis_rx_tlast;
assign m_axis_cq_tvalid = s_axis_rx_tvalid && cq_sel;

assign m_axis_rc_tdata  = s_axis_rx_tdata;
assign m_axis_rc_tkeep  = s_axis_rx_tkeep;
assign m_axis_rc_tlast  = s_axis_rx_tlast;
assign m_axis_rc_tvalid = s_axis_rx_tvalid && !cq_sel;

assign s_axis_rx_tready = (cq_sel) ? m_axis_cq_tready : m_axis_rc_tready;


assign cfg_interrupt_assert = 1'b0;
assign cfg_interrupt_stat   = 1'b0;
assign cfg_pciecap_interrupt_msgnum = 5'h1;

usdr_app_generic_us #(
    .I2C_SPEED(I2C_SPEED),
    .I2C_CLOCK_STRETCHING(I2C_CLOCK_STRETCHING),
    .HUL_BUS_SPEED(MASTER_BUS_SPEED),
    .PUL_BUS_SPEED(MASTER_BUS_SPEED),
    .IGPI_COUNT(IGPI_COUNT),
    .IGPO_COUNT(IGPO_COUNT),
    .COLLAPSE_RQ_EVENT(1'b0),
    .COLLAPSE_CC_REPLY(1'b1),
    .SPI_WIDTH(32'h00_00_00_10),
    .SPI_DIV(32'h80_80_80_80),
    .SPI_COUNT(1),
    .EGPIO_PRESENT(1'b1),
    .EGPIO_WIDTH(14),
    .UART_PRESENT(1'b1),
    .RFFE_PRESENT(RFFE_PRESENT),
    .RFFE_BUS_COUNT(RFFE_BUS_COUNT),
    .ULTRA_SCALE(0),
    .C_DATA_WIDTH(C_DATA_WIDTH),
    .NO_TX(0),
    .USB2_PRESENT(USB2_PRESENT),
    .USDR_PID(USDR_PID),
    .USE_EXT_DAC_CLK(1'b1),
    .TX_EX_CORE(TX_EX_CORE),
    .TX_INITIAL_TS_COMP(0) // No compensation yet TBD
) gen_app (
    .hrst(igp_rst),
    .hclk(igp_clk),

    .s_axis_cc_tdata(s_axis_cc_tdata),
    .s_axis_cc_tkeep(s_axis_cc_tkeep),
    .s_axis_cc_tlast(s_axis_cc_tlast),
    .s_axis_cc_tvalid(s_axis_cc_tvalid),
    .s_axis_cc_tuser(s_axis_cc_tuser),
    .s_axis_cc_tready(s_axis_cc_tready),

    .s_axis_rq_tdata(s_axis_rq_tdata),
    .s_axis_rq_tkeep(s_axis_rq_tkeep),
    .s_axis_rq_tlast(s_axis_rq_tlast),
    .s_axis_rq_tvalid(s_axis_rq_tvalid),
    .s_axis_rq_tuser(s_axis_rq_tuser),
    .s_axis_rq_tready(s_axis_rq_tready),

    .m_axis_cq_tdata(m_axis_cq_tdata),
    .m_axis_cq_tlast(m_axis_cq_tlast),
    .m_axis_cq_tvalid(m_axis_cq_tvalid),
    .m_axis_cq_tuser(m_axis_cq_tuser),
    .m_axis_cq_tkeep(m_axis_cq_tkeep),
    .m_axis_cq_tready(m_axis_cq_tready),

    .m_axis_rc_tdata(m_axis_rc_tdata),
    .m_axis_rc_tlast(m_axis_rc_tlast),
    .m_axis_rc_tvalid(m_axis_rc_tvalid),
    .m_axis_rc_tuser(m_axis_rc_tuser),
    .m_axis_rc_tkeep(m_axis_rc_tkeep),
    .m_axis_rc_tready(m_axis_rc_tready),

    // PCIe Flow control
    .pcie7s_tx_buf_av(pcie7s_tx_buf_av),

    // pci interrupts
    .cfg_completer_id(cfg_completer_id),
    .cfg_max_payload_size(cfg_max_payload_size),
    .cfg_max_read_req_size(cfg_max_read_req_size),

    .cfg_interrupt_msienable(cfg_interrupt_msienable),
    .cfg_interrupt_rdy(cfg_interrupt_rdy),
    .cfg_interrupt(cfg_interrupt),
    .cfg_interrupt_di(cfg_interrupt_di),
    .cfg_interrupt_mmenable(cfg_interrupt_mmenable),

    // streaming
    .adc_clk_ext(clk_dsp),        // Currently we don't use EXTADC clk, but reserve for future use
    .adc_rst_ext(clk_dsp_fe_rst), // Currently we don't use EXTADC clk, but reserve for future use
    .adc_realigned(adc_fifo_data),
    .adc_fifo_valid(adc_fifo_valid),
    .rx_ready(adc_fifo_ready),
    .rx_streaming(rx_streaming),
    .adc_ch_enable(),

    .dac_clk_ext(dac_fifo_clk), //todo remove me!!!!
    .dac_rst_ext(dac_rst_ext),
    .dac_realigned(dac_fifo_data),
    .dac_fifo_valid(dac_fifo_valid),
    .tx_ready(dac_fifo_ready),
    .tx_streaming(txd_enable),

    .cfg_port_wvalid({ cfg_tx_wvalid, cfg_rx_wvalid}),
    .cfg_port_wready({ cfg_tx_wready, cfg_rx_wready}),
    //.cfg_port_wdata ({ cfg_tx_wdata,  cfg_rx_wdata}),
    .cfg_port_wdata (cfg_wdata),

    .cfg_port_rvalid({ cfg_tx_rvalid, cfg_rx_rvalid }),
    .cfg_port_rready({ cfg_tx_rready, cfg_rx_rready }),
    .cfg_port_rdata ({ cfg_tx_rdata,  cfg_rx_rdata }),
   // .cfg_port_rdata({ cntr_txclk_m_clk,  /*cntr_rxclk_f_clk*/ cfg_rx_rdata }),

    .prst(igp_rst),
    .pclk(igp_clk),

    // per
    .sda_in({alt_i2c_sda_in, sda_in}),
    .scl_in({alt_i2c_scl_in, scl_in}),
    .sda_out_eo({alt_i2c_sda_out_oe, sda_out_eo}),
    .scl_out_eo({alt_i2c_scl_out_oe, scl_out_eo}),

    .spi_mosi(spi_mosi),
    .spi_miso(spi_miso),
    .spi_sclk(spi_sclk),
    .spi_sen(spi_sen),

    .uart_rxd(sel_uart_rxd),
    .uart_txd(sel_uart_txd),

    .rffe_sclk(rffe_sclk),
    .rffe_sdata_in(rffe_sdata_in),
    .rffe_sdata_out(rffe_sdata_out),
    .rffe_sdata_out_eo(rffe_sdata_out_eo),

    .flash_dout(flash_dout),
    .flash_din(flash_din),
    .flash_ndrive(flash_ndrive),
    .flash_ncs(flash_ncs),
    .flash_sck(flash_sck),

    .egpio_data_out(egpio_data_out),
    .egpio_data_oe(egpio_data_oe),
    .egpio_data_in(egpio_data_in),
    .egpio_altf0_active(egpio_altf0_active),
    .egpio_alt0_in(egpio_alt0_in),
    .egpio_alt0_out(egpio_alt0_out),
    .egpio_alt0_out_oe(egpio_alt0_out_oe),

    .igpo_data(intgpo),
    .igpo_strobe(igpo_s),
    .igpi_data(intgpi),

    .pps_on_in(pps_on_in),
    .sysref_gen(sysref_gen),

    //usb2 ulphi & control
    .phy_rst(usb2_wrapper_rst),
    .phy_clk(usb2_phy_clk),
    .phy_do(usb2_phy_do),
    .phy_di(usb2_phy_di),
    .phy_doe(usb2_phy_doe),
    .phy_dir(usb2_phy_dir),
    .phy_nxt(usb2_phy_nxt),
    .phy_stp(usb2_phy_stp),

    .usb_bus_active(USB2_PRESENT && usb2_altrst_valid),
    .usb_bus_reset(usb_bus_reset)
);

reg [27:0] cntr_div;
reg        cntr_latch = 0;
always @(posedge igp_clk) begin
    cntr_div <= cntr_div + 1'b1;
    if (cntr_div == 124_999_9) begin //10 ms update cycle
        cntr_div   <= 0;
        cntr_latch <= ~cntr_latch;
    end
end

generate
if (!USE_EXT_RXFE) begin
clock_measurement #(.POSEDGE_ONLY(1'b1), .GEN_WIDTH(4), .CNT_WIDTH(28)) cntr_rxclk_f_meas(
    .meas_clk_i(rxclk_f_clk),
    .ref_pulse_i(cntr_latch),
    .ref_rst_i(igp_rst),
    .meas_data_o(cntr_rxclk_f_clk)
);
end
if (!USE_EXT_TXFE) begin
clock_measurement #(.POSEDGE_ONLY(1'b1), .GEN_WIDTH(4), .CNT_WIDTH(28)) cntr_txclk_m_meas(
    .meas_clk_i(txclk_m_clk),
    .ref_pulse_i(cntr_latch),
    .ref_rst_i(igp_rst),
    .meas_data_o(cntr_txclk_m_clk)
);
end
endgenerate


// SDA -              GPLED0 / GPIO0
// SCL -              GPLED1 / GPIO1
// PPS                         GPIO2
// device_uart_rxd -- UART_TX  GPIO3
// device_uart_txd -- UART_RX  GPIO4
// SYSREF_GEN                  GPIO7
// RFFE_SDATA2                 GPIO10
// RFFE_SCLK                   GPIO11
// RFFE_SDATA0                 GPIO12
// RFFE_SDATA1                 GPIO1   (no function of its own, follows RFFE mode)
// RFFE_SDATA3                 not a GPIO, rffe_sdata3_* ports

localparam GPIO_FUNC_SDA         = 0;
localparam GPIO_FUNC_SCL         = 1;
localparam GPIO_FUNC_PPS         = 2;
localparam GPIO_FUNC_UART_TX     = 3;
localparam GPIO_FUNC_UART_RX     = 4;
localparam GPIO_FUNC_TDD_SW      = 5;
localparam GPIO_FUNC_SYSREF_GEN  = 7;
localparam GPIO_FUNC_RFFE_SDATA2 = 10;
localparam GPIO_FUNC_RFFE_SCLK   = 11;
localparam GPIO_FUNC_RFFE_SDATA0 = 12;

// RFFE_SDATA1 shares GPIO1 with SCL. The alternative function of GPIO1
// already selects the I2C pins, so GPIO1 goes to RFFE together with the
// other three pins, whatever its own function is
localparam GPIO_RFFE_SDATA1      = 1;

// TX PA front end control. IGPO_TXPAFE_CTRL[7] set takes three pins away
// from their GPIO / alternative functions and drives them as outputs:
//   IGPO_TXPAFE_CTRL[2] -> GPLED1  (TX_SEL_PA2_DIS)
//   IGPO_TXPAFE_CTRL[1] -> GPIO4   (TX_BAND_SWITCH)
//   IGPO_TXPAFE_CTRL[0] -> GPIO13  (TX_PA1_DIS)
localparam GPIO_TX_PA1_DIS       = 13;
localparam GPIO_TX_BAND_SWITCH   = 4;
localparam UGPIO_TX_SEL_PA2_DIS  = 17; // GPLED1 in user_gpio

localparam [17:0] TXPAFE_PINS    = (18'd1 << UGPIO_TX_SEL_PA2_DIS) |
                                   (18'd1 << GPIO_TX_PA1_DIS) |
                                   (18'd1 << GPIO_TX_BAND_SWITCH);

wire        txpafe_ovr  = intgpo[IGPO_TXPAFE_CTRL * 8 + 7];
wire [17:0] txpafe_mask = txpafe_ovr ? TXPAFE_PINS : 18'd0;
wire [17:0] txpafe_out  = ({17'd0, intgpo[IGPO_TXPAFE_CTRL * 8 + 2]} << UGPIO_TX_SEL_PA2_DIS) |
                          ({17'd0, intgpo[IGPO_TXPAFE_CTRL * 8 + 1]} << GPIO_TX_BAND_SWITCH) |
                          ({17'd0, intgpo[IGPO_TXPAFE_CTRL * 8 + 0]} << GPIO_TX_PA1_DIS);


wire alt_i2c_pins   = egpio_altf0_active[GPIO_FUNC_SDA] && egpio_altf0_active[GPIO_FUNC_SCL];
wire alt_uart_tx    = egpio_altf0_active[GPIO_FUNC_UART_TX];
wire alt_uart_rx    = egpio_altf0_active[GPIO_FUNC_UART_RX];
wire alt_sysref_gen = egpio_altf0_active[GPIO_FUNC_SYSREF_GEN];

// RFFE mode needs all three RFFE functions selected
assign rffe_mode_active        = RFFE_PRESENT &&
                                 egpio_altf0_active[GPIO_FUNC_RFFE_SDATA2] &&
                                 egpio_altf0_active[GPIO_FUNC_RFFE_SCLK] &&
                                 egpio_altf0_active[GPIO_FUNC_RFFE_SDATA0];

wire [RFFE_BUS_COUNT-1:0] rffe_sdata_drive = rffe_mode_active ? rffe_sdata_out_eo : {RFFE_BUS_COUNT{1'b0}};

// IGPO_RFFE_CTRL[0] set swaps the pins of RFFE_SCLK and RFFE_SDATA2: SCLK
// goes out on GPIO10 and SDATA of bus 2 is on GPIO11, for a slave that has
// the two lines crossed on the board. The slaves of the other three buses
// get no clock then (their SCLK line carries SDATA of bus 2), so they do
// not answer and their buses read as empty.
wire rffe_swap_sdata2  = intgpo[IGPO_RFFE_CTRL * 8 + 0];

wire rffe_pin11_out    = rffe_swap_sdata2 ? rffe_sdata_out[2]   : rffe_sclk;
wire rffe_pin11_out_oe = rffe_swap_sdata2 ? rffe_sdata_drive[2] : rffe_mode_active;
wire rffe_pin10_out    = rffe_swap_sdata2 ? rffe_sclk           : rffe_sdata_out[2];
wire rffe_pin10_out_oe = rffe_swap_sdata2 ? rffe_mode_active    : rffe_sdata_drive[2];
wire rffe_sdata2_pin   = rffe_swap_sdata2 ? egpio_alt0_in[GPIO_FUNC_RFFE_SCLK] :
                                            egpio_alt0_in[GPIO_FUNC_RFFE_SDATA2];

// I2C on GPIO0 / GPIO1 has no SCL pin in RFFE mode: the bus goes nowhere,
// the master sees both lines high and GPIO0 is released
wire alt_i2c_off    = alt_i2c_pins && rffe_mode_active;

// The same for I2C on GPLED0 / GPLED1 while TX PA FE control owns GPLED1
wire alt_i2c_led_off = !alt_i2c_pins && txpafe_ovr;

wire [1:0] agpio_led_oe        = alt_i2c_pins    ? 2'b11 :
                                 alt_i2c_led_off ? 2'b00 : { alt_i2c_scl_out_oe, alt_i2c_sda_out_oe };
wire [1:0] agpio_led_out       = alt_i2c_pins ? { ~txd_enable, ~rxd_enable } : 2'b00;

wire [1:0] agpio_i2c_oe        = alt_i2c_pins ? { alt_i2c_scl_out_oe, alt_i2c_sda_out_oe } : egpio_data_oe[1:0];
wire [1:0] agpio_i2c_out       = alt_i2c_pins ? 2'b00                                      : egpio_data_out[1:0];

wire [1:0] agpio_lo_oe         = { rffe_mode_active ? rffe_sdata_drive[1] : agpio_i2c_oe[1],
                                   alt_i2c_off      ? 1'b0                : agpio_i2c_oe[0] };
wire [1:0] agpio_lo_out        = { rffe_mode_active ? rffe_sdata_out[1]   : agpio_i2c_out[1],
                                   agpio_i2c_out[0] };

wire [17:0] agpio_oe           = { agpio_led_oe,  1'b0, egpio_data_oe[14:2],  agpio_lo_oe  };
wire [17:0] agpio_out          = { agpio_led_out, 1'b0, egpio_data_out[14:2], agpio_lo_out };

assign user_gpio_oe            = agpio_oe | txpafe_mask;
assign user_gpio_out           = (agpio_out & ~txpafe_mask) | (txpafe_out & txpafe_mask);
assign egpio_data_in           = user_gpio_in[14:0];

wire   alt_i2c_nobus           = alt_i2c_off || alt_i2c_led_off;
assign alt_i2c_sda_in          = alt_i2c_nobus ? 1'b1 : alt_i2c_pins ? egpio_alt0_in[GPIO_FUNC_SDA] : user_gpio_in[16];
assign alt_i2c_scl_in          = alt_i2c_nobus ? 1'b1 : alt_i2c_pins ? egpio_alt0_in[GPIO_FUNC_SCL] : user_gpio_in[17];

assign pps_on_in               = egpio_alt0_in[GPIO_FUNC_PPS];
// UART_RX shares GPIO4 with TX_BAND_SWITCH: the line idles while the pin is taken
assign sel_uart_rxd            = !alt_uart_rx ? uart_rxd :
                                 txpafe_ovr   ? 1'b1     : egpio_alt0_in[GPIO_FUNC_UART_RX];

// A bus reads 0 (no slave) while its pin is not in RFFE mode
assign rffe_sdata_in           = !rffe_mode_active ? {RFFE_BUS_COUNT{1'b0}} :
                                 { rffe_sdata3_in,
                                   rffe_sdata2_pin,
                                   user_gpio_in[GPIO_RFFE_SDATA1],
                                   egpio_alt0_in[GPIO_FUNC_RFFE_SDATA0] };

assign rffe_sdata3_out         = rffe_sdata_out[3];
assign rffe_sdata3_out_eo      = rffe_sdata_drive[3];

assign egpio_alt0_out[7:0]     = { sysref_gen, 3'b000, sel_uart_txd, 3'b000 };
assign egpio_alt0_out_oe[7:0]  = { alt_sysref_gen, 3'b000,  alt_uart_tx, 1'b0, alt_i2c_scl_out_oe, alt_i2c_sda_out_oe };

//                                 14:13  RFFE_SDATA0          RFFE_SCLK          RFFE_SDATA2        9:8
//                                                             (IGPO_RFFE_CTRL[0]: the two swapped)
assign egpio_alt0_out[14:8]    = { 2'b00, rffe_sdata_out[0],   rffe_pin11_out,    rffe_pin10_out,    2'b00 };
assign egpio_alt0_out_oe[14:8] = { 2'b00, rffe_sdata_drive[0], rffe_pin11_out_oe, rffe_pin10_out_oe, 2'b00 };


wire [1:0] clk_tr_sel = intgpo[8 * IGPO_CLKMEAS + 1 : 8 * IGPO_CLKMEAS + 0];

reg [27:0] ref_clk_counter = 0;
reg        ref_clk_trgigger = 0;
always @(posedge igp_clk) begin
  if (igp_rst) begin
    ref_clk_counter  <= 0;
    ref_clk_trgigger <= 0;
  end else begin
    ref_clk_counter <= ref_clk_counter + 1'b1;
    if (ref_clk_counter == MASTER_BUS_SPEED / 2 - 1) begin
        ref_clk_trgigger <= ~ref_clk_trgigger;
        ref_clk_counter <= 0;
    end
  end
end

wire pps_sig = (clk_tr_sel == 2) ? 0 : (clk_tr_sel == 1) ? ref_clk_trgigger : pps_on_in;

/*
clock_measurement #(.POSEDGE_ONLY(1'b1), .GEN_WIDTH(4), .CNT_WIDTH(28)) clk_1pps_meas(
    .meas_clk_i(rxclk_f_clk),
    .ref_pulse_i(pps_sig),
    .ref_rst_i(igp_rst),
    .meas_data_o(intgpi[IGPI_CLK1PPS * 8 + 31:IGPI_CLK1PPS * 8 + 0])
);
*/
assign uart_txd     = alt_uart_tx ? 1'b0 : sel_uart_txd;

`ifdef HAVE_VIO_CLKMEAS
wire [31:0] rx_clkmeas;
wire [31:0] tx_clkmeas;

vio_clks vio_clks(
    .clk(igp_clk),
    .probe_in0(rx_clkmeas),
    .probe_in1(tx_clkmeas)
);

clock_measurement #(.POSEDGE_ONLY(1'b1), .GEN_WIDTH(4), .CNT_WIDTH(28)) tx_meas(
    .meas_clk_i(txclk_m_clk),
    .ref_pulse_i(ref_clk_trgigger),
    .ref_rst_i(igp_rst),
    .meas_data_o(tx_clkmeas)
);
clock_measurement #(.POSEDGE_ONLY(1'b1), .GEN_WIDTH(4), .CNT_WIDTH(28)) rx_meas(
    .meas_clk_i(rxclk_f_clk),
    .ref_pulse_i(ref_clk_trgigger),
    .ref_rst_i(igp_rst),
    .meas_data_o(rx_clkmeas)
);
`endif


////////////////////////////////////////////////////////////////////////////////
// USB2 PHY
assign usb2_wrapper_rst = (USB2_PRESENT && usb2_altrst_valid) ? usb2_altrst_logicrst : intgpo[IGPO_USB2_CFG * 8 + 0];
assign usb2_phy_nrst    = (USB2_PRESENT && usb2_altrst_valid) ? usb2_altrst_phynrst  : intgpo[IGPO_USB2_CFG * 8 + 1];


endmodule

