`timescale 1ns / 1ps
`default_nettype none

// Drop-in replacement for usdr_rx_chain (same ports and parameters, same register map).
//
// usdr_rx_chain runs everything at i_clk / 2 and spends one CORDIC and two FIR channels
// (I, Q) per receive channel, all channels fed with the same ADC samples. Here the whole
// DSP path runs at the interleaved I/Q clock i_clk instead, so each receive channel only
// costs a time slot:
//
//   i_clk domain (BUFG):
//   1  IOB registers on i_data / i_sel (falling edge, as the ISERDES in usdr_rx_chain),
//      1:2 demux by i_sel into I/Q pairs, one pair every
//      other clock (pair registers hold for two clocks, valid has 50% duty)
//   2  DC corrector and IQ imbalance correction (iq_corr, CFG_REG_IQIMB_*)
//      at the pair rate
//   3  every pair is issued twice to one CORDIC (cordic_1), as virtual channel 0 (NCO0)
//      and virtual channel 1 (NCO1), so the CORDIC stream is fully used:
//         I/Q:  P0 P0 P1 P1 ..      phase:  nco0(0) nco1(0) nco0(1) nco1(1) ..
//   4  reconf_dsp_fir with 2 data channels (I, Q) and 2 time-multiplexed channels
//      (MULTIPLEX_BITS = 1), same microcode as usdr_rx_chain
//   5  width extension: channel 0 output is held until channel 1 arrives, one word
//      { ch1 Q, ch1 I, ch0 Q, ch0 I } (same layout as usdr_rx_chain)
//   o_clk domain (i_clk / 2, BUFR + BUFG):
//   6  clock-crossing FIFO, dc_estimator
//
// For the same ADC sample stream and the same reset alignment the output words are
// identical to usdr_rx_chain with L_RX_CHANS = 2, for any IQ correction setting (NCO phase
// of sample s is (s + 2) * inc, as in usdr_rx_chain). With L_RX_CHANS = 1 the second virtual channel is still processed
// (the FIR program rate needs two slots per pair) but only channel 0 is output.
// L_RX_CHANS > 2 does not fit into two clocks per pair and is not supported.

module usdr_rx_chain_ex #(
    parameter IN_WIDTH = 12,
    parameter OUT_WIDTH = 16,
    parameter L_RX_CHANS = 1,
    parameter ULTRA_SCALE = 1'b0,
    parameter NEG_POLARITY = 1'b1,
    parameter HAS_DC_ESTIMATOR = 1'b1,
    parameter ROUNDING = 1'b1,
    parameter IN_NEGEDGE = 1'b1     // capture i_data / i_sel on the falling edge of i_clk (as usdr_rx_chain)
) (
    input wire                                   i_clk,
    input wire [IN_WIDTH-1:0]                    i_data,
    input wire                                   i_sel,

    output wire                                  o_clk,
    output wire [2 * OUT_WIDTH * L_RX_CHANS-1:0] o_data,
    output wire                                  o_valid,
    input  wire                                  o_ready,
    output wire                                  o_rst,

    // Configuration DDC
    input wire                      cfg_clk,
    input wire                      cfg_rst,

    input wire                      cfg_wvalid,
    output wire                     cfg_wready,
    input wire [31:0]               cfg_wdata,

    output wire                    cfg_rvalid,
    input wire                     cfg_rready,
    output wire [31:0]             cfg_rdata,

    output wire                    cfg_rx_rst
);

assign cfg_wready = 1'b1;
assign cfg_rvalid = 1'b1;

localparam DSPPHASE_WIDTH = 32;
localparam DSP_WIDTH      = OUT_WIDTH;
localparam CORDIC_WIDTH   = 17;
localparam NC             = 2;                  // virtual channels in the DSP stream
localparam OUT_CHANS      = L_RX_CHANS;         // 1 or 2

genvar i;

////////////////////////////////////////////////////////////////////////////////
// Clocks
wire clk;           // i_clk, DSP domain
wire clk_div_o;
wire oclk;          // i_clk / 2, output domain

BUFG clk_bufg(.I(i_clk), .O(clk));

BUFR #(.BUFR_DIVIDE("2")) mrcc_div2(
    .I(i_clk),
    .O(clk_div_o),
    .CE(1'b1),
    .CLR(1'b0)
);
BUFG clk_div_bufg(.I(clk_div_o), .O(oclk));

assign o_clk = oclk;

////////////////////////////////////////////////////////////////////////////////
// Resets / configuration synchronizers
reg  ddr_reset_cfg;
reg  ddr_resete_cfg;
reg  igp_dsp_cfg_rst;
reg  adc_dc_corr_en_cfg;

wire rst;           // DSP reset, clk
wire rst_o;         // DSP reset, oclk
wire adc_dc_corr_en;

synchronizer  #(.INIT(1)) ddr_reset_sync     (.clk(clk),  .rst(1'b0), .a_in(ddr_reset_cfg),      .s_out(rst));
synchronizer  #(.INIT(1)) ddr_reset_o_sync   (.clk(oclk), .rst(1'b0), .a_in(ddr_reset_cfg),      .s_out(rst_o));
synchronizer  #(.INIT(1)) ddr_reset_ext_sync (.clk(oclk), .rst(1'b0), .a_in(ddr_resete_cfg),     .s_out(o_rst));
synchronizer  #(.INIT(1)) dc_en_reg_sync     (.clk(clk),  .rst(1'b0), .a_in(adc_dc_corr_en_cfg), .s_out(adc_dc_corr_en));

////////////////////////////////////////////////////////////////////////////////
// 1:2 demux
//        __    __    __    __    _
// CLK   /  \__/  \__/  \__/  \__/
// DATA   I0  | Q0  | I1  | Q1  |
// SEL   _____/     \_____/     \_     (NEG_POLARITY: I on SEL = 0)
//
// pair_now marks the clock that holds Q with I in the previous register; never two in a
// row, so the pair rate is at most i_clk / 2 whatever i_sel does.
localparam I_SEL = NEG_POLARITY ? 1'b0 : 1'b1;

// IOB capture. usdr_rx_chain takes ISERDESE2 Q1/Q3 in DDR mode, i.e. the samples taken on
// the falling edge of i_clk; IN_NEGEDGE keeps that sampling point, then the samples are
// retimed to the rising edge.
(* IOB = "TRUE" *) reg [IN_WIDTH-1:0] in_data_iob;
(* IOB = "TRUE" *) reg                in_sel_iob;
reg [IN_WIDTH-1:0]                    in_data;
reg                                   in_sel;
reg [IN_WIDTH-1:0]                    in_data_p;

generate
if (IN_NEGEDGE) begin: cap_neg
    always @(negedge clk) begin
        in_data_iob <= i_data;
        in_sel_iob  <= i_sel;
    end
end else begin: cap_pos
    always @(posedge clk) begin
        in_data_iob <= i_data;
        in_sel_iob  <= i_sel;
    end
end
endgenerate

always @(posedge clk) begin
    in_data   <= in_data_iob;
    in_sel    <= in_sel_iob;
    in_data_p <= in_data;
end

reg [IN_WIDTH-1:0] dm_i;
reg [IN_WIDTH-1:0] dm_q;
reg                dm_valid;

wire pair_now = (in_sel != I_SEL) && !dm_valid;

always @(posedge clk) begin
    dm_valid <= !rst && pair_now;
    if (pair_now) begin
        dm_i <= in_data_p;
        dm_q <= in_data;
    end
end

// extend to OUT_WIDTH
wire [OUT_WIDTH - 1:0] dm_ext_q = dm_q <<< (OUT_WIDTH - IN_WIDTH);
wire [OUT_WIDTH - 1:0] dm_ext_i = dm_i <<< (OUT_WIDTH - IN_WIDTH);

////////////////////////////////////////////////////////////////////////////////
// DC corrector, one sample every other clock (outputs hold between samples)
wire [2*OUT_WIDTH - 1:0] adc_dc_corr_vals;
wire                     adc_dccorr_valid;
wire [OUT_WIDTH - 1:0]   adc_dccorr_q;
wire [OUT_WIDTH - 1:0]   adc_dccorr_i;

dsp_dc_corr #(.WIDTH(OUT_WIDTH)) dc_corr (
    .clk(clk),
    .rst(rst),
    .in_data({ dm_ext_q, dm_ext_i }),
    .in_valid(dm_valid),

    .out_data({ adc_dccorr_q, adc_dccorr_i }),
    .out_valid(adc_dccorr_valid),
    .cfg_dc_corr_en(adc_dc_corr_en),
    .corr_data(adc_dc_corr_vals)
);

////////////////////////////////////////////////////////////////////////////////
// IQ imbalance correction (iq_corr, as usdr_rx_chain / usdr_tx_chain), CFG_REG_IQIMB_0..3 =
// AMP_I, AMP_Q, TAN_I, TAN_Q written by the host (usdr_ctrl.c usdr_calc_iqimb()):
//   I' = AMP_I * I + TAN_Q * Q
//   Q' = AMP_Q * Q + TAN_I * I
// 24-bit signed coefficients, 17-bit output (CORDIC input width) from product bits [38:22],
// so 0x400000 = 1.0 (host RX scale AMP_COMP_2CH_0DB). Power-up value: identity.
// iq_corr registers on in_valid, so its output holds between the pair-rate valid pulses.
localparam IQ_CFG_WIDTH = 24;

reg  [IQ_CFG_WIDTH-1:0] cfg_amp_i;      // cfg_clk domain, quasi-static (as usdr_tx_chain)
reg  [IQ_CFG_WIDTH-1:0] cfg_amp_q;
reg  [IQ_CFG_WIDTH-1:0] cfg_tan_i;
reg  [IQ_CFG_WIDTH-1:0] cfg_tan_q;

wire [OUT_WIDTH:0]      iq_i;
wire [OUT_WIDTH:0]      iq_q;
wire                    iq_valid;

iq_corr #(.WIDTH(OUT_WIDTH), .CFG_WIDTH(IQ_CFG_WIDTH), .OUT_WIDTH(OUT_WIDTH + 1)) iq_corr (
    .clk(clk),
    .rst(rst),

    .cfg_amp({cfg_amp_q, cfg_amp_i}),
    .cfg_tan({cfg_tan_q, cfg_tan_i}),

    .in_data({ adc_dccorr_q, adc_dccorr_i }),
    .in_valid(adc_dccorr_valid),

    .out_data({ iq_q, iq_i }),
    .out_valid(iq_valid)
);

////////////////////////////////////////////////////////////////////////////////
// NCOs + CORDIC, two virtual channels per pair
//
// nco_acc[c] is the phase of the next sample of channel c. usdr_rx_chain runs its NCO
// from reset at the pair rate and its first sample reaches the CORDIC two pairs after
// reset, so sample s is rotated by (s + 2) * inc; start at 2 * inc to match.
wire [NC * DSPPHASE_WIDTH-1:0] adc_dsp_cordic_phase;

reg                            dccorr_valid_d;
reg  [DSPPHASE_WIDTH-1:0]      nco_acc [0:NC-1];

reg                            cin_valid;
reg  [DSPPHASE_WIDTH-1:0]      cin_nco;
reg  [DSP_WIDTH:0]             cin_i;
reg  [DSP_WIDTH:0]             cin_q;

generate
for (i = 0; i < NC; i = i + 1) begin: ncos
    wire [DSPPHASE_WIDTH-1:0] inc = adc_dsp_cordic_phase[DSPPHASE_WIDTH * i +: DSPPHASE_WIDTH];
    always @(posedge clk) begin
        if (rst) begin
            nco_acc[i] <= { inc[DSPPHASE_WIDTH-2:0], 1'b0 };
        end else if (dccorr_valid_d) begin
            nco_acc[i] <= nco_acc[i] + inc;
        end
    end
end
endgenerate

always @(posedge clk) begin
    dccorr_valid_d <= !rst && iq_valid;
    cin_valid      <= !rst && (iq_valid || dccorr_valid_d);
    cin_nco        <= iq_valid ? nco_acc[0] : nco_acc[1];
    cin_i          <= iq_i;
    cin_q          <= iq_q;
end

wire [CORDIC_WIDTH - 1:0] nco_phase = { cin_nco[31], cin_nco[31], cin_nco[31:34 - CORDIC_WIDTH] };
wire [DSP_WIDTH:0]        ncoi_data_i = cin_i;
wire [DSP_WIDTH:0]        ncoi_data_q = cin_q;
wire [40:0]               ncoi_data_native = { ncoi_data_q[DSP_WIDTH:DSP_WIDTH - 16], 7'h0, ncoi_data_i[DSP_WIDTH:DSP_WIDTH - 16] };
wire [47:0]               ncoo_data_native;
wire                      ncoo_valid;

cordic_1 c1(
    .aclk(clk),
    .aresetn(!rst),
    .s_axis_phase_tdata(nco_phase),
    .s_axis_phase_tvalid(cin_valid),
    .s_axis_cartesian_tdata(ncoi_data_native),
    .s_axis_cartesian_tvalid(cin_valid),
    .m_axis_dout_tdata(ncoo_data_native),
    .m_axis_dout_tvalid(ncoo_valid)
);

wire [2 * DSP_WIDTH - 1:0] ncoo_data = { ncoo_data_native[39:24], ncoo_data_native[15:0] };

// The CORDIC has a fixed latency and never drops samples, so its output alternates
// channel 0, 1, 0, .. from reset
reg ncoo_chan;
always @(posedge clk) begin
    if (rst) begin
        ncoo_chan <= 1'b0;
    end else if (ncoo_valid) begin
        ncoo_chan <= ~ncoo_chan;
    end
end

////////////////////////////////////////////////////////////////////////////////
// FIR filter
localparam STAGES    = 8;
localparam CFG_WIDTH = 8;

wire [STAGES-1:0]   igp_prg_data;
wire                igp_prg_strobe;
wire [STAGES-1:0]   dsp_dspchain_prg_data;
wire                dsp_dspchain_prg_valid;
wire                fir_dsp_uload_rst;

synchronizer  #(.INIT(1)) dsp_uload_rst_sync (.clk(clk),   .rst(1'b0), .a_in(igp_dsp_cfg_rst), .s_out(fir_dsp_uload_rst));

axis_cc_fifo #(
    .WIDTH(STAGES)
) igpdsprxcfg_fifo (
    .rx_clk(cfg_clk),
    .rx_rst(igp_dsp_cfg_rst),

    .s_rx_tdata(igp_prg_data),
    .s_rx_tvalid(igp_prg_strobe),
    .s_rx_tready(),

    .tx_clk(clk),
    .tx_rst(fir_dsp_uload_rst),

    .m_tx_tdata(dsp_dspchain_prg_data),
    .m_tx_tvalid(dsp_dspchain_prg_valid),
    .m_tx_tready(1'b1)
);

wire                       fir_valid;
wire [2 * DSP_WIDTH - 1:0] fir_data;
wire                       fir_chan;

reconf_dsp_fir #(
    .IN_WIDTH(DSP_WIDTH),
    .CHANS(2),
    .OUT_WIDTH(DSP_WIDTH),
    .CFG_WIDTH(CFG_WIDTH),
    .STAGES(STAGES),
    .ULTRA_SCALE(ULTRA_SCALE),
    .ROUNDING(ROUNDING),
    .MULTIPLEX_BITS(1)
) rx_reconf (
    .rst(rst),
    .clk(clk),

    .in_valid(ncoo_valid),
    .in_data(ncoo_data),
    .in_channel(ncoo_chan),
    .in_ready(),

    .out_valid(fir_valid),
    .out_data(fir_data),
    .out_channel(fir_chan),
    .out_ready(1'b1),

    .cfg_valid(dsp_dspchain_prg_valid),
    .cfg_data(dsp_dspchain_prg_data),
    .cfg_e_omux({STAGES{1'b0}}),
    .alarm_ovf()
);

////////////////////////////////////////////////////////////////////////////////
// Width extension: { ch1, ch0 } words
localparam ADC_STATIC_ERROR = ROUNDING ? 0 : 2;
localparam OW = 2 * OUT_WIDTH * OUT_CHANS;

wire [2 * DSP_WIDTH - 1:0] fir_data_c;
generate
for (i = 0; i < 2; i = i + 1) begin: static_err
    assign fir_data_c[OUT_WIDTH * i +: OUT_WIDTH] = fir_data[OUT_WIDTH * i +: OUT_WIDTH] + ADC_STATIC_ERROR;
end
endgenerate

reg  [OW - 1:0]            wext_data;
reg                        wext_valid;

generate
if (OUT_CHANS == 1) begin: wext_1
    always @(posedge clk) begin
        wext_valid <= !rst && fir_valid && (fir_chan == 1'b0);
        if (fir_valid && fir_chan == 1'b0)
            wext_data <= fir_data_c;
    end
end else begin: wext_2
    reg [2 * DSP_WIDTH - 1:0] wext_ch0;
    always @(posedge clk) begin
        wext_valid <= !rst && fir_valid && (fir_chan == 1'b1);
        if (fir_valid && fir_chan == 1'b0)
            wext_ch0 <= fir_data_c;
        if (fir_valid && fir_chan == 1'b1)
            wext_data <= { fir_data_c, wext_ch0 };
    end
end
endgenerate

////////////////////////////////////////////////////////////////////////////////
// Clock crossing to o_clk. At most one word every two clocks of i_clk, i.e. one per o_clk.
axis_cc_fifo #(
    .WIDTH(OW),
    .DEEP(16)
) out_fifo (
    .rx_clk(clk),
    .rx_rst(rst),

    .s_rx_tdata(wext_data),
    .s_rx_tvalid(wext_valid),
    .s_rx_tready(),

    .tx_clk(oclk),
    .tx_rst(rst_o),

    .m_tx_tdata(o_data),
    .m_tx_tvalid(o_valid),
    .m_tx_tready(o_ready)
);

////////////////////////////////////////////////////////////////////////////////
// Configurator (same register map as usdr_rx_chain)
reg [15:0] reg_nco0_l;
reg [15:0] reg_nco0_h;
reg [15:0] reg_nco1_l;
reg [15:0] reg_nco1_h;

assign adc_dsp_cordic_phase = { reg_nco1_h, reg_nco1_l, reg_nco0_h, reg_nco0_l };

localparam [7:0]
    CFG_REG_RESET = 0,
    CFG_REG_DCCTRL = 1,
    CFG_REG_IQIMB_0 = 2,
    CFG_REG_IQIMB_1 = 3,
    CFG_REG_IQIMB_2 = 4,
    CFG_REG_IQIMB_3 = 5,
    CFG_REG_DC_EST = 6, // DC estimator
    CFG_REG_NCO0_L = 8,
    CFG_REG_NCO0_H = 9,
    CFG_REG_NCO1_L = 10,
    CFG_REG_NCO1_H = 11,
    CFG_REG_DSP_LD = 64,
    CFG_REG_RD_ADDR_MSK = 128;

wire       rd_reg_update = cfg_wdata[31];
wire [6:0] wr_addr = cfg_wdata[30:24];
reg [6:0]  rb_bank_addr;
reg [7:0]  rb_sel_addr;

wire      dc_est_rst_lclk;
reg       ctrl_dc_est_rst;
reg [7:0] ctrl_dc_est_acc;
synchronizer  #(.INIT(1)) dc_estim_start     (.clk(oclk), .rst(rst_o), .a_in(ctrl_dc_est_rst), .s_out(dc_est_rst_lclk));

wire [7:0]  cfg_baddr = cfg_wdata[23:16];

always @(posedge cfg_clk) begin
    if (cfg_rst) begin
        ddr_reset_cfg   <= 1'b1;
        igp_dsp_cfg_rst <= 1'b1;
        cfg_amp_i       <= 24'h400000;
        cfg_amp_q       <= 24'h400000;
        cfg_tan_i       <= 24'h000000;
        cfg_tan_q       <= 24'h000000;
    end else begin
        if (cfg_wvalid) begin
            if (rd_reg_update) begin
                { rb_bank_addr, rb_sel_addr } <= cfg_wdata[30:16];
            end else begin
                case (wr_addr)
                    CFG_REG_RESET: begin
                        ddr_reset_cfg   <= cfg_wdata[0];
                        igp_dsp_cfg_rst <= cfg_wdata[1];
                        ddr_resete_cfg  <= cfg_wdata[3];
                    end
                    CFG_REG_DCCTRL: adc_dc_corr_en_cfg <= cfg_wdata[0];
                    CFG_REG_IQIMB_0: cfg_amp_i <= cfg_wdata[IQ_CFG_WIDTH-1:0];
                    CFG_REG_IQIMB_1: cfg_amp_q <= cfg_wdata[IQ_CFG_WIDTH-1:0];
                    CFG_REG_IQIMB_2: cfg_tan_i <= cfg_wdata[IQ_CFG_WIDTH-1:0];
                    CFG_REG_IQIMB_3: cfg_tan_q <= cfg_wdata[IQ_CFG_WIDTH-1:0];
                    CFG_REG_NCO0_L: reg_nco0_l <= cfg_wdata;
                    CFG_REG_NCO0_H: reg_nco0_h <= cfg_wdata;
                    CFG_REG_NCO1_L: reg_nco1_l <= cfg_wdata;
                    CFG_REG_NCO1_H: reg_nco1_h <= cfg_wdata;

                    CFG_REG_DC_EST: begin
                        if (cfg_baddr == 0) begin
                            ctrl_dc_est_rst <= cfg_wdata;
                        end
                        if (cfg_baddr == 1) begin
                            ctrl_dc_est_acc <= cfg_wdata;
                        end
                    end

                endcase
            end
        end
    end
end

assign igp_prg_data   = cfg_wdata[7:0];
assign igp_prg_strobe = cfg_wvalid && !rd_reg_update && (wr_addr == CFG_REG_DSP_LD);

localparam [2:0]
    ADDR_BANK_CLKMEAS = 2,
    ADDR_BANK_RAW_DC  = 4,
    ADDR_BANK_DC_EST  = 6;

wire rb_dc_estim  = (rb_bank_addr == ADDR_BANK_DC_EST);

wire [31:0] rb_dc_estim_meas;
wire [2:0]  rb_dc_estim_w = rb_sel_addr[2:0];

assign cfg_rdata =
    rb_dc_estim  ? rb_dc_estim_meas :
    adc_dc_corr_vals;

assign cfg_rx_rst = ddr_resete_cfg;

generate
if (HAS_DC_ESTIMATOR) begin: dc_est_g
    wire [7:0]         count;
    wire [32 * 4 -1:0] dc_meas;

    assign rb_dc_estim_meas =
        rb_dc_estim_w == 4 ? dc_meas[31:0] :
        rb_dc_estim_w == 5 ? dc_meas[63:32] :
        rb_dc_estim_w == 6 ? dc_meas[95:64] :
        rb_dc_estim_w == 7 ? dc_meas[127:96] : count;

    dc_estimator #(.CHANS(2 * L_RX_CHANS), .IN_WIDTH(OUT_WIDTH), .OUT_WIDTH(32), .CNT_WIDTH(8)) dc_est (
        .clk(oclk),
        .rst(dc_est_rst_lclk),

        .in_data(o_data),
        .in_valid(o_valid),
        .in_acc(ctrl_dc_est_acc),

        .out_data(dc_meas),
        .out_cnt(count)
    );
end else begin: no_dc_est
    assign rb_dc_estim_meas = 32'h0;
end
endgenerate

endmodule

`default_nettype wire
