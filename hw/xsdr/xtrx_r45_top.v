// SPDX-License-Identifier: CERN-OHL-P
//
// Copyright 2022-2024 Wavelet Lab
//
//
module xtrx_r45_top #(
    parameter [7:0] DEVICE_ID = 8'h2e,
    parameter [7:0] DEVICE_REVISION = 1
)(
  output  [1:0] pci_exp_txp,
  output  [1:0] pci_exp_txn,
  input   [1:0] pci_exp_rxp,
  input   [1:0] pci_exp_rxn,

  input    sys_clk_p,
  input    sys_clk_n,

  // LMS SPI
  output   lms_sdio,
  output   lms_sclk,
  input    lms_sdo,
  output   lms_sen,

  // LMS generic
  output   lms_reset_n,
  output   lms_rxen,
  output   lms_txen,
  output   lms_ldo_en,

  // LMS port1 - TX
  output        lml1_txnrx,
  input         lml1_clk_m,
  output        lml1_clk_f,
  inout         lml1_iqsel,
  inout [11:0]  lml1_diq,

  // LMS port2 - RX
  output        lml2_txnrx,
  input         lml2_clk_m,
  output        lml2_clk_f,
  inout         lml2_iqsel,
  inout [11:0]  lml2_diq,

  // USB2 Phy
  inout [7:0]   usb_d,
  input         usb_clk,
  output        usb_nrst,
  input         usb_dir,
  inout         usb_stp,
  input         usb_nxt,

  // FLASH
  inout [3:0]   flash_d,
  output        flash_fcs_b,

  // GPIO
  inout [11:0]  gpio,

  // I2C_BUS2 (vio: LP8758 [LMS])
  inout         sda2,
  inout         scl2,

  //////////////////////
  // XTRX specific

  // INTERNAL CONTROL
  output        tx_switch,
  output        rx_switch_1,
  output        rx_switch_2,

  output        led_2,

  output        en_tcxo,
  output        ext_clk,
  output        en_gps,
  output        iovcc_sel,
  output        en_smsigio,

  // GPS
  input         gps_pps,
  input         gps_txd,
  output        gps_rxd,

  // I2C_BUS1 (3v3: TMP108, LTC26x6, LP8758 [FPGA])
  inout         sda1,
  inout         scl1,

  input         fpga_clk_vctcxo,
  output        usb_26m,

  input         sys_rst_n
);

wire       igpo_ext_clk;
wire       igpo_en_gps;
wire       igpo_iovcc_sel;
wire       igpo_en_smsigio;

wire       igpo_txsw;
wire [1:0] igpo_rxsw;

wire       spi_mosi;
wire       spi_sclk;
wire       spi_sen;
wire       spi_miso;

wire       sdae_in;
wire       scle_in;
wire       sdae_out_eo;
wire       scle_out_eo;

wire       use_i2c_alt;
wire       alt_sda_out_eo;
wire       alt_scl_out_eo;

wire       uart_rxd;
wire       uart_txd;

wire       sys_rst_n_ext;
IBUF pcie_reset_n(   .O(sys_rst_n_ext), .I(sys_rst_n));

OBUF en_tcxo_obuf(   .O(en_tcxo),       .I(1'b1)); // FIXME!!!

OBUF ext_clk_obuf(   .O(ext_clk),       .I(igpo_ext_clk));
OBUF en_gps_obuf(    .O(en_gps),        .I(igpo_en_gps));
OBUF iovcc_sel_obuf( .O(iovcc_sel),     .I(igpo_iovcc_sel));
OBUF en_smsigio_obuf(.O(en_smsigio),    .I(igpo_en_smsigio));

OBUF txsw_obuf(      .O(tx_switch),     .I(igpo_txsw));
OBUF rxsw0_obuf(     .O(rx_switch_1),   .I(igpo_rxsw[0]));
OBUF rxsw1_obuf(     .O(rx_switch_2),   .I(igpo_rxsw[1]));

OBUF uart_txd_obuf( .I(uart_txd), .O(gps_rxd) );
IBUF uart_rxd_ibuf( .I(gps_txd), .O(uart_rxd) );

wire cfg_done_step_0;
wire sda2_out_cfg_eo;
wire scl2_out_cfg_eo;
wire sda2_out_eo = (cfg_done_step_0) ? sdae_out_eo : sda2_out_cfg_eo;
wire scl2_out_eo = (cfg_done_step_0) ? scle_out_eo : scl2_out_cfg_eo;

IOBUF sda1_buf ( .IO(sda2), .I(1'b0), .T(~sda2_out_eo), .O(sdae_in));
IOBUF scl1_buf ( .IO(scl2), .I(1'b0), .T(~scl2_out_eo), .O(scle_in));

wire cfg_clk;
wire cfg_rst;

// 3.0VA is required for 26Mhz oscillator before we initialize USB PHY
xtrx_init_pme_va3p0 pme_init(
    .clk(cfg_clk),
    .rst(cfg_rst),

    .sda_in(sdae_in),
    .sda_out_eo(sda2_out_cfg_eo),
    .scl_out_eo(scl2_out_cfg_eo),

    .done(cfg_done_step_0)
);

// Wait for voltage to stabilize
reg [24:0] cfg_timer;
always @(posedge cfg_clk) begin
    if (~cfg_done_step_0) begin
        cfg_timer <= 0;
    end else begin
        cfg_timer <= cfg_timer + 1'b1;
    end
end
wire cfg_done_step_1 = cfg_timer[24];

wire xtrx_i2c_sel;

// xsdr_common_top #(
ssdrpro_common_top #(
    .DEVICE_ID(DEVICE_ID),
    .DEVICE_REVISION(DEVICE_REVISION),
    .SINGLE_MMCM(1'b0)
) common (
    .pci_exp_txp(pci_exp_txp),
    .pci_exp_txn(pci_exp_txn),
    .pci_exp_rxp(pci_exp_rxp),
    .pci_exp_rxn(pci_exp_rxn),

    .sys_clk_p(sys_clk_p),
    .sys_clk_n(sys_clk_n),

    // LMS SPI
    .lms_sdio(lms_sdio),
    .lms_sclk(lms_sclk),
    .lms_sdo(lms_sdo),
    .lms_sen(lms_sen),

    // LMS generic
    .lms_reset_n(lms_reset_n),
    .lms_rxen(lms_rxen),
    .lms_txen(lms_txen),
    .lms_ldo_en(lms_ldo_en),

    // LMS port1 - TX
    .lml1_txnrx(lml1_txnrx),
    .lml1_clk_m(lml1_clk_m),
    .lml1_clk_f(lml1_clk_f),
    .lml1_iqsel(lml1_iqsel),
    .lml1_diq(lml1_diq),

    // LMS port2 - RX
    .lml2_txnrx(lml2_txnrx),
    .lml2_clk_m(lml2_clk_m),
    .lml2_clk_f(lml2_clk_f),
    .lml2_iqsel(lml2_iqsel),
    .lml2_diq(lml2_diq),

    // USB2 Phy
    .usb_d(usb_d),
    .usb_clk(usb_clk),
    .usb_nrst(usb_nrst),
    .usb_dir(usb_dir),
    .usb_stp(usb_stp),
    .usb_nxt(usb_nxt),

    // FLASH
    .flash_d(flash_d),
    .flash_fcs_b(flash_fcs_b),

    // GPIO
    .gpio(gpio),

    // FPGA_PMIC, DAC, TMP
    .sda2(sda1),
    .scl2(scl1),

    ///////////////////////////////
    // common control
    .igpo_txsw(igpo_txsw),
    .igpo_rxsw(igpo_rxsw),

    .led_internal(len_2),

    .uart_txd(uart_txd),
    .uart_rxd(uart_rxd),

    .usb_clk_en(), //TODO:
    .igpo_ext_clk(igpo_ext_clk),

    .xsdr_ldoen(),

    .xtrx_en_gps(igpo_en_gps),
    .xtrx_iovcc_sel(igpo_iovcc_sel),
    .xtrx_en_smsigio(igpo_en_smsigio),
    .xtrx_i2c_sel(xtrx_i2c_sel),

    .sdae_in(sdae_in),
    .scle_in(scle_in),
    .sdae_out_eo(sdae_out_eo),
    .scle_out_eo(scle_out_eo),
    .second_i2c_sec(xtrx_i2c_sel),

    .gpled_gpio_out(),
    .gpled_gpio_oe(),
    .gpled_gpio_in(2'b11),

    .external_clock(1'b0),
    .sys_rst_n_ext(sys_rst_n_ext),

    .excfg_clk(cfg_clk),
    .excfg_rst(cfg_rst),
    .excfg_done(cfg_done_step_1)
);


wire   fpga_clk_vctcxo_buf;
wire   fpga_clk_vctcxo_buf_i;
IBUF   fpga_clk_vctcxo_ibuf (.O(fpga_clk_vctcxo_buf_i), .I(fpga_clk_vctcxo));

BUFR #(.BUFR_DIVIDE("BYPASS")) fpga_clk_vctcxo_bufg (
  .I(fpga_clk_vctcxo_buf_i),
  .O(fpga_clk_vctcxo_buf),
  .CE(),
  .CLR()
);

OBUF   usb_26m_buf( .O(usb_26m), .I(fpga_clk_vctcxo_buf));

endmodule

