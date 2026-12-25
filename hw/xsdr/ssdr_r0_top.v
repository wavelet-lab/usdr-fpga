// SPDX-License-Identifier: CERN-OHL-P
//
// Copyright 2022-2024 Wavelet Lab
//
//
module ssdr_r0_top #(
    parameter [7:0] DEVICE_ID = 8'h31,
//    parameter [7:0] DEVICE_REVISION = 0,
    parameter [0:0] SSDR_R1 = 1'b1,
    parameter [0:0] SSDR_R0_RESET = 1'b0
)(
  output  [1:0] pci_exp_txp,
  output  [1:0] pci_exp_txn,
  input   [1:0] pci_exp_rxp,
  input   [1:0] pci_exp_rxn,

  input         sys_clk_p,
  input         sys_clk_n,

  // LMS SPI
  output        lms_sdio,
  output        lms_sclk,
  input         lms_sdo,
  output        lms_sen,

  // LMS generic
  output        lms_reset_n,
  output        lms_rxen,
  output        lms_txen,
  output        lms_ldo_en,

  // LML1 - TX
  output        lml1_txnrx,
  input         lml1_clk_m,
  output        lml1_clk_f,
  inout         lml1_iqsel,
  inout [11:0]  lml1_diq,

  // LML2 - RX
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

  // EXTERNAL GPIO
  inout [6:0]   gpio,

  // I2C_BUS2 (LP8758)
  inout         sda2,
  inout         scl2,

  //////////////////////
  // XSDR/SSDR specific
  inout [1:0]   gpled,

  // INTERNAL CONTROL
  output        rxsw,
  output        txsw,

  output        gpledint,

  output        intref_sw,
  output        usb_clk_en,
  output        ldoen,

  // LMS8001 control
  inout  [2:0]  lms8_gpio,
  output        lms8_sen,
  output        lms8_reset_n,

  // External sync clock
  input         fpga_ref_p,
  input         fpga_ref_n,

  input [1:0]   board_id
);

localparam [7:0] DEVICE_REVISION = SSDR_R1 ? 8'h00 : 8'hff;
wire sys_rst_n_ext = SSDR_R1 ? fpga_ref_n : SSDR_R0_RESET ? lms8_gpio[2] : 1'b1;

wire led_internal;
wire igpo_usb_clk_en;
wire igpo_ldoen;
wire igpo_ext_clk;

wire       igpo_txsw;
wire [1:0] igpo_rxsw;

// intref_sw 0: EXTCLK -> LMS
// intref_sw 1: INT26M -> LMS
OBUF intref_sw_obuf(   .O(intref_sw),    .I(~igpo_ext_clk));
OBUF usb_clk_en_obuf(  .O(usb_clk_en),   .I(igpo_usb_clk_en));
OBUF ldoen_obuf(       .O(ldoen),        .I(igpo_ldoen));
OBUF gpledint_obuf(    .O(gpledint),     .I(~led_internal)); // LED is inverted

OBUF txsw_obuf(        .O(txsw),         .I(igpo_txsw));
OBUF rxsw_obuf(        .O(rxsw),         .I(igpo_rxsw[0]));

wire ssdr_rev14 = (board_id == 2'b00);

OBUFT rxsw_rev14(      .O(lms8_gpio[0]), .T(~ssdr_rev14), .I(igpo_rxsw[1]));

wire [1:0] gpled_gpio_out;
wire [1:0] gpled_gpio_oe;
wire [1:0] gpled_gpio_in;

genvar j;
generate
for (j = 0; j < 2; j = j + 1) begin: gpioleds
  IOBUF gpled_buf(
    .IO(gpled[j]),
    .I(gpled_gpio_out[j]),
    .T(~gpled_gpio_oe[j]),
    .O(gpled_gpio_in[j])
  );
end
endgenerate

// xsdr_common_top #(
ssdrpro_common_top #(
    .DEVICE_ID(DEVICE_ID),
    .DEVICE_REVISION(DEVICE_REVISION),
    .EGPIO_COUNT(7),
    .HAS_LMS8(1),
    .EGPIO_ALT_MODE1(1),
    .HAS_RESET(SSDR_R1 || SSDR_R0_RESET)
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

    // I2C_BUS2 (vio: LP8758 [LMS])
    .sda2(sda2),
    .scl2(scl2),

    ///////////////////////////////
    // common control
    .igpo_txsw(igpo_txsw),
    .igpo_rxsw(igpo_rxsw),

    .led_internal(led_internal),

    .uart_txd(1'b1),
    .uart_rxd(),

    .usb_clk_en(igpo_usb_clk_en),
    .igpo_ext_clk(igpo_ext_clk),

    .xsdr_ldoen(igpo_ldoen),

    .xtrx_en_gps(),
    .xtrx_iovcc_sel(),
    .xtrx_en_smsigio(),
    .xtrx_i2c_sel(),

    .sdae_in(1'b1),
    .scle_in(1'b1),
    .sdae_out_eo(),
    .scle_out_eo(),
    .second_i2c_sec(1'b0),

    .gpled_gpio_out(gpled_gpio_out),
    .gpled_gpio_oe(gpled_gpio_oe),
    .gpled_gpio_in(gpled_gpio_in),

    .lms8_sen(lms8_sen),
    .lms8_reset_n(lms8_reset_n),
  
    .external_clock(1'b0),
    .sys_rst_n_ext(sys_rst_n_ext), // TODO fsm reset

    .excfg_clk(),
    .excfg_rst(),
    .excfg_done(1'b1),

    .board_rev({1'b1, board_id})
);

endmodule

