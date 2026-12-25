`timescale 1ns / 1ps
`default_nettype none

// Drop-in replacement for usdr_tx_chain (same ports and parameters, same register map).
//
// usdr_tx_chain runs its DSP at o_clk / 2 with one CORDIC and two FIR channels (I, Q) per
// transmit channel, sums the channels, and moves the result to o_clk for the I/Q
// interleaved output. Here the DSP runs at o_clk and the transmit channels share one
// CORDIC and one 2-channel FIR by time slots:
//
//   i_clk domain (o_clk / 2, BUFR + BUFG), user side:
//   1  DC test generator mux, clock-crossing FIFO to o_clk
//   o_clk domain (BUFG):
//   2  width reduction: each word { ch1 Q, ch1 I, ch0 Q, ch0 I } goes to the FIR as
//      channel 0 then channel 1
//   3  reconf_dsp_fir with 2 data channels (I, Q), 2 time-multiplexed channels
//      (MULTIPLEX_BITS = 1), same microcode as usdr_tx_chain
//   4  one CORDIC (cordic_1); NCO0 for channel 0 samples, NCO1 for channel 1 samples.
//      The NCOs advance once per two clocks (= one o_clk / 2 cycle, as in usdr_tx_chain)
//   5  channel sum, IQ corrector, DC corrector + clamp, one I/Q pair every other clock
//   6  I/Q interleave, IOB registers, forwarded clock (ODDR)
//
// For the same input stream and the same NCO/stream start alignment the output is
// identical to usdr_tx_chain with L_TX_CHANS = 2 (the CLK_D2 variant, i.e. the default).
// With L_TX_CHANS = 1 the FIR still runs two slots (the program rate needs them), the
// second slot carries a copy of channel 0 and is not summed. L_TX_CHANS > 2 is not
// supported. On input underrun the last I/Q pair is repeated.

module usdr_tx_chain_ex #(
    parameter OUT_WIDTH = 12,
    parameter IN_WIDTH = 16,
    parameter L_TX_CHANS = 1,
    parameter ULTRA_SCALE = 1'b0,
    parameter NEG_POLARITY = 1'b1,
    parameter DC_GENERATOR = 1'b1
) (
    input wire                                  o_clk,
    output wire [OUT_WIDTH-1:0]                 o_data,
    output wire                                 o_sel,
    output wire                                 o_clk_fwd,

    output wire                                  i_clk,
    input wire [2 * IN_WIDTH * L_TX_CHANS-1:0]   i_data,
    input wire                                   i_valid,
    output wire                                  i_ready,
    output wire                                  i_rst,
    input wire                                   i_enable,

    // Configuration DDC
    input wire                     cfg_clk,
    input wire                     cfg_rst,

    input wire                     cfg_wvalid,
    output wire                    cfg_wready,
    input wire [31:0]              cfg_wdata,

    output wire                    cfg_rvalid,
    input wire                     cfg_rready,
    output wire [31:0]             cfg_rdata,

    output wire                    cfg_tx_rst
);

assign cfg_wready = 1'b1;
assign cfg_rvalid = 1'b1;

localparam DSPPHASE_WIDTH = 32;
localparam DSP_WIDTH      = IN_WIDTH;
localparam CORDIC_WIDTH   = 17;
localparam IW             = 2 * IN_WIDTH * L_TX_CHANS;

genvar i;

////////////////////////////////////////////////////////////////////////////////
// Clocks
wire clk;           // o_clk, DSP + output domain
wire clk_div_o;
wire dclk;          // o_clk / 2, user side

BUFG clk_bufg(.I(o_clk), .O(clk));

BUFR #(.BUFR_DIVIDE("2")) mrcc_div2(
    .I(o_clk),
    .O(clk_div_o),
    .CE(1'b1),
    .CLR(1'b0)
);
BUFG clk_div_bufg(.I(clk_div_o), .O(dclk));

assign i_clk = dclk;

////////////////////////////////////////////////////////////////////////////////
// Resets / synchronizers
reg  ddr_reset_cfg;
reg  ddr_resete_cfg;
reg  ddr_reset_nco_cfg;
reg  igp_dsp_cfg_rst;

wire rst;           // DSP reset, clk
wire rst_d;         // DSP reset, dclk
wire nco_rst;
wire enable;

synchronizer  #(.INIT(1)) ddr_reset_sync     (.clk(clk),  .rst(1'b0),          .a_in(ddr_reset_cfg),     .s_out(rst));
synchronizer  #(.INIT(1)) ddr_reset_d_sync   (.clk(dclk), .rst(1'b0),          .a_in(ddr_reset_cfg),     .s_out(rst_d));
synchronizer  #(.INIT(1)) ddr_reset_ext_sync (.clk(dclk), .rst(1'b0),          .a_in(ddr_resete_cfg),    .s_out(i_rst));
synchronizer  #(.INIT(1)) ddr_reset_nco_sync (.clk(clk),  .rst(ddr_reset_cfg), .a_in(ddr_reset_nco_cfg), .s_out(nco_rst));
synchronizer  #(.INIT(0)) enable_sync        (.clk(clk),  .rst(1'b0),          .a_in(i_enable),          .s_out(enable));

////////////////////////////////////////////////////////////////////////////////
// User side: DC generator, clock crossing
reg [IN_WIDTH - 1:0] dc_const_ai;
reg [IN_WIDTH - 1:0] dc_const_aq;
reg [IN_WIDTH - 1:0] dc_const_bi;
reg [IN_WIDTH - 1:0] dc_const_bq;
reg                  dc_const_enable;

wire [4 * IN_WIDTH - 1:0] dc_const = { dc_const_bq, dc_const_bi, dc_const_aq, dc_const_ai };
wire [IW - 1:0]           mux_data = (DC_GENERATOR && dc_const_enable) ? dc_const[IW - 1:0] : i_data;

wire [IW - 1:0]           in_word;
wire                      in_word_valid;
wire                      in_word_ready;

axis_cc_fifo #(
    .WIDTH(IW),
    .DEEP(16)
) in_fifo (
    .rx_clk(dclk),
    .rx_rst(rst_d),

    .s_rx_tdata(mux_data),
    .s_rx_tvalid(i_valid),
    .s_rx_tready(i_ready),

    .tx_clk(clk),
    .tx_rst(rst),

    .m_tx_tdata(in_word),
    .m_tx_tvalid(in_word_valid),
    .m_tx_tready(in_word_ready)
);

////////////////////////////////////////////////////////////////////////////////
// Width reduction: channel 0, then channel 1 of every word
reg                        fir_in_chan;
wire                       fir_in_ready;
wire [2 * DSP_WIDTH - 1:0] fir_in_data = (L_TX_CHANS > 1 && fir_in_chan) ? in_word[IW - 1 -: 2 * DSP_WIDTH] : in_word[2 * DSP_WIDTH - 1:0];

assign in_word_ready = fir_in_ready && fir_in_chan;

always @(posedge clk) begin
    if (rst) begin
        fir_in_chan <= 1'b0;
    end else if (in_word_valid && fir_in_ready) begin
        fir_in_chan <= ~fir_in_chan;
    end
end

////////////////////////////////////////////////////////////////////////////////
// FIR filter
localparam STAGES    = 8;
localparam CFG_WIDTH = 8;

wire [STAGES-1:0]   dsp_dspchain_prg_data;
wire                dsp_dspchain_prg_valid;
wire [STAGES-1:0]   igp_prg_data;
wire                igp_prg_strobe;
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

wire                       duc_valid;
wire [2 * DSP_WIDTH - 1:0] duc_data;
wire                       duc_chan;

reconf_dsp_fir #(
    .IN_WIDTH(DSP_WIDTH),
    .CHANS(2),
    .OUT_WIDTH(DSP_WIDTH),
    .CFG_WIDTH(CFG_WIDTH),
    .STAGES(STAGES),
    .ULTRA_SCALE(ULTRA_SCALE),
    .BACKPRESSURE(1'b1),
    .HAS_C_PORT(1'b0),
    .EXTERNAL_OMUX(1'b0),
    .MULTIPLEX_BITS(1)
) tx_reconf (
    .rst(rst),
    .clk(clk),

    .in_valid(in_word_valid),
    .in_data(fir_in_data),
    .in_channel(fir_in_chan),
    .in_ready(fir_in_ready),

    .out_valid(duc_valid),
    .out_data(duc_data),
    .out_channel(duc_chan),
    .out_ready(1'b1),

    .cfg_valid(dsp_dspchain_prg_valid),
    .cfg_data(dsp_dspchain_prg_data),
    .cfg_e_omux({STAGES{1'b0}}),
    .alarm_ovf()
);

////////////////////////////////////////////////////////////////////////////////
// NCOs + CORDIC
//
// usdr_tx_chain advances its NCOs every o_clk / 2 cycle from the NCO reset; nco_tick
// marks every other clock here. Both channels of one FIR output pair use the NCO values
// of the same tick (channel 1's value is snapshotted with channel 0).
wire [2 * DSPPHASE_WIDTH-1:0] dac_dsp_cordic_phase;

reg                         nco_tick;
reg  [DSPPHASE_WIDTH-1:0]   nco_acc0;
reg  [DSPPHASE_WIDTH-1:0]   nco_acc1;
reg  [DSPPHASE_WIDTH-1:0]   nco1_snap;

always @(posedge clk) begin
    if (nco_rst) begin
        nco_tick <= 1'b0;
        nco_acc0 <= 0;
        nco_acc1 <= 0;
    end else begin
        nco_tick <= ~nco_tick;
        if (nco_tick) begin
            nco_acc0 <= nco_acc0 + dac_dsp_cordic_phase[DSPPHASE_WIDTH-1:0];
            nco_acc1 <= nco_acc1 + dac_dsp_cordic_phase[2*DSPPHASE_WIDTH-1:DSPPHASE_WIDTH];
        end
    end
end

reg                         cin_valid;
reg  [DSPPHASE_WIDTH-1:0]   cin_nco;
reg  [2 * DSP_WIDTH - 1:0]  cin_data;

always @(posedge clk) begin
    if (duc_valid && !duc_chan)
        nco1_snap <= nco_acc1;

    cin_valid <= !rst && duc_valid;
    cin_nco   <= duc_chan ? nco1_snap : nco_acc0;
    cin_data  <= duc_data;
end

wire [DSP_WIDTH:0]        ncoi_data_i = { cin_data[IN_WIDTH - 1],     cin_data[IN_WIDTH - 1:0] };
wire [DSP_WIDTH:0]        ncoi_data_q = { cin_data[2 * IN_WIDTH - 1], cin_data[2 * IN_WIDTH - 1:IN_WIDTH] };
wire [CORDIC_WIDTH - 1:0] nco_phase   = { cin_nco[31], cin_nco[31], cin_nco[31:34 - CORDIC_WIDTH] };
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

// Use extra bit since rotation can increase amplitude up to sqrt(2)
wire [DSP_WIDTH:0] ncoo_i = ncoo_data_native[16:0];
wire [DSP_WIDTH:0] ncoo_q = ncoo_data_native[40:24];

// fixed latency, no drops: output alternates channel 0, 1, .. from reset
reg ncoo_chan;
always @(posedge clk) begin
    if (rst) begin
        ncoo_chan <= 1'b0;
    end else if (ncoo_valid) begin
        ncoo_chan <= ~ncoo_chan;
    end
end

////////////////////////////////////////////////////////////////////////////////
// Channel sum, one pair every other clock
localparam EX_BITS   = $clog2(L_TX_CHANS);
localparam ACC_WIDTH = EX_BITS + DSP_WIDTH + 1; //18 bits for 2-NCO 16bit data

reg  [DSP_WIDTH:0]     ch0_i;
reg  [DSP_WIDTH:0]     ch0_q;
reg  [ACC_WIDTH-1:0]   acc_i;
reg  [ACC_WIDTH-1:0]   acc_q;
reg                    acc_valid;

always @(posedge clk) begin
    acc_valid <= 1'b0;
    if (ncoo_valid && !ncoo_chan) begin
        ch0_i <= ncoo_i;
        ch0_q <= ncoo_q;
        if (L_TX_CHANS == 1) begin
            acc_i     <= $signed(ncoo_i);
            acc_q     <= $signed(ncoo_q);
            acc_valid <= !rst;
        end
    end
    if (ncoo_valid && ncoo_chan && L_TX_CHANS > 1) begin
        acc_i     <= $signed(ch0_i) + $signed(ncoo_i);
        acc_q     <= $signed(ch0_q) + $signed(ncoo_q);
        acc_valid <= !rst;
    end
end

// IQ-corrector
localparam IQ_CFG_WIDTH = 24;
localparam TX_OUT_WIDTH = 16;

reg [IQ_CFG_WIDTH-1:0] cfg_amp_i;
reg [IQ_CFG_WIDTH-1:0] cfg_amp_q;
reg [IQ_CFG_WIDTH-1:0] cfg_tan_i;
reg [IQ_CFG_WIDTH-1:0] cfg_tan_q;

wire [TX_OUT_WIDTH-1:0] acc_corr_q;
wire [TX_OUT_WIDTH-1:0] acc_corr_i;
wire                    acc_corr_valid;

iq_corr #(.WIDTH(ACC_WIDTH), .CFG_WIDTH(IQ_CFG_WIDTH), .OUT_WIDTH(TX_OUT_WIDTH)) iq_corr (
    .clk(clk),
    .rst(rst),

    .cfg_amp({cfg_amp_q, cfg_amp_i}),
    .cfg_tan({cfg_tan_q, cfg_tan_i}),

    .in_data({acc_q, acc_i}),
    .in_valid(acc_valid),

    .out_data({acc_corr_q, acc_corr_i}),
    .out_valid(acc_corr_valid)
);

// DC-corrector and clamp (two stages per pair, as usdr_tx_chain per o_clk / 2 cycle)
reg [11:0]                corr_i;
reg [11:0]                corr_q;
reg [TX_OUT_WIDTH - 1:0]  corrected_i;
reg [TX_OUT_WIDTH - 1:0]  corrected_q;
reg [TX_OUT_WIDTH - 2:0]  corrected_clp_i;
reg [TX_OUT_WIDTH - 2:0]  corrected_clp_q;
reg                       clp_valid;

localparam CLAMP_MAX = { 1'b0, {(TX_OUT_WIDTH - 2){1'b1}}};
localparam CLAMP_MIN = { 1'b1, {(TX_OUT_WIDTH - 2){1'b0}}};

always @(posedge clk) begin
    clp_valid <= !rst && acc_corr_valid;
    if (rst) begin
        corrected_i <= 0;
        corrected_q <= 0;
    end
    if (!enable) begin
        corrected_clp_i <= 0;
        corrected_clp_q <= 0;
    end else if (acc_corr_valid) begin
        corrected_i <= $signed(acc_corr_i) + $signed(corr_i);
        corrected_q <= $signed(acc_corr_q) + $signed(corr_q);

        corrected_clp_i <= ( corrected_i[TX_OUT_WIDTH-1-:2] == 2'b10 ? CLAMP_MAX : corrected_i[TX_OUT_WIDTH-1-:2] == 2'b01 ? CLAMP_MIN : corrected_i[TX_OUT_WIDTH - 2:0] );
        corrected_clp_q <= ( corrected_q[TX_OUT_WIDTH-1-:2] == 2'b10 ? CLAMP_MAX : corrected_q[TX_OUT_WIDTH-1-:2] == 2'b01 ? CLAMP_MIN : corrected_q[TX_OUT_WIDTH - 2:0] );
    end
end

wire [OUT_WIDTH-1:0] serder_i = corrected_clp_i[TX_OUT_WIDTH - 2 -:OUT_WIDTH];
wire [OUT_WIDTH-1:0] serder_q = corrected_clp_q[TX_OUT_WIDTH - 2 -:OUT_WIDTH];

////////////////////////////////////////////////////////////////////////////////
// I/Q interleave (same output format as usdr_tx_chain: I with SEL = 1, Q with SEL = 0)
//
// A pair arrives every other clock; it is taken at the I slot and its Q is kept for the
// next slot. The interleaver starts with the first pair after enable.
reg                  ser_run;
reg [OUT_WIDTH-1:0]  ser_q_hold;
reg [OUT_WIDTH-1:0]  txd_iob_data_s;
reg                  txd_iob_iqsel_s;

(* IOB = "true" *) reg [OUT_WIDTH-1:0] lms_txd_r;
(* IOB = "true" *) reg                 lms_txiqsel_r;

always @(posedge clk) begin
    if (rst || !enable) begin
        ser_run <= 1'b0;
    end else if (clp_valid) begin
        ser_run <= 1'b1;
    end
end

always @(posedge clk) begin
    lms_txd_r     <= txd_iob_data_s;
    lms_txiqsel_r <= txd_iob_iqsel_s;

    if (!ser_run) begin
        txd_iob_data_s  <= 0;
        txd_iob_iqsel_s <= 0;
    end else begin
        txd_iob_iqsel_s <= ~txd_iob_iqsel_s;
        txd_iob_data_s  <= (txd_iob_iqsel_s) ? ser_q_hold : serder_i;
        if (!txd_iob_iqsel_s)
            ser_q_hold  <= serder_q;
    end
end

assign o_data     = lms_txd_r;
assign o_sel      = lms_txiqsel_r;
ODDR txclk_f_oddr( .Q(o_clk_fwd), .D1(1'b0), .D2(1'b1), .CE(1'b1), .C(clk), .R(1'b0));

////////////////////////////////////////////////////////////////////////////////
// Configurator (same register map as usdr_tx_chain)
reg [15:0] reg_nco0_l;
reg [15:0] reg_nco0_h;
reg [15:0] reg_nco1_l;
reg [15:0] reg_nco1_h;
reg        clk_phase;   // OSERDES variant of usdr_tx_chain only, kept for the register map

assign dac_dsp_cordic_phase = { reg_nco1_h, reg_nco1_l, reg_nco0_h, reg_nco0_l };

localparam [7:0]
    CFG_REG_RESET = 0,
    CFG_REG_DCCTRL = 1,
    CFG_REG_IQIMB_0 = 2,
    CFG_REG_IQIMB_1 = 3,
    CFG_REG_IQIMB_2 = 4,
    CFG_REG_IQIMB_3 = 5,
    CFG_REG_DC_GEN = 7, // DC test signal generator
    CFG_REG_NCO0_L = 8,
    CFG_REG_NCO0_H = 9,
    CFG_REG_NCO1_L = 10,
    CFG_REG_NCO1_H = 11,
    CFG_REG_DSP_LD = 64,
    CFG_REG_RD_ADDR_MSK = 128;

wire       rd_reg_update = cfg_wdata[31];
wire [6:0] wr_addr = cfg_wdata[30:24];
reg [6:0]  rd_addr;

wire [7:0]  cfg_baddr = cfg_wdata[23:16];

always @(posedge cfg_clk) begin
    if (cfg_rst) begin
        ddr_reset_cfg   <= 1'b1;
        igp_dsp_cfg_rst <= 1'b1;
    end else begin
        if (cfg_wvalid) begin
            if (rd_reg_update) begin
                rd_addr <= wr_addr;
            end else begin
                case (wr_addr)
                    CFG_REG_RESET: begin
                        ddr_reset_cfg   <= cfg_wdata[0];
                        igp_dsp_cfg_rst <= cfg_wdata[1];
                        ddr_resete_cfg  <= cfg_wdata[3];
                        clk_phase       <= cfg_wdata[7];
                        ddr_reset_nco_cfg <= cfg_wdata[8]; // NCO phase reset
                    end
                    CFG_REG_DCCTRL: begin
                        corr_i  <= cfg_wdata[11:0];
                        corr_q  <= cfg_wdata[23:12];
                    end

                    CFG_REG_DC_GEN: begin
                        case (cfg_baddr[2:0])
                        0: dc_const_enable <= cfg_wdata;
                        4: dc_const_ai     <= cfg_wdata;
                        5: dc_const_aq     <= cfg_wdata;
                        6: dc_const_bi     <= cfg_wdata;
                        7: dc_const_bq     <= cfg_wdata;
                        endcase
                    end

                    CFG_REG_IQIMB_0: cfg_amp_i <= cfg_wdata;
                    CFG_REG_IQIMB_1: cfg_amp_q <= cfg_wdata;
                    CFG_REG_IQIMB_2: cfg_tan_i <= cfg_wdata;
                    CFG_REG_IQIMB_3: cfg_tan_q <= cfg_wdata;

                    CFG_REG_NCO0_L: reg_nco0_l <= cfg_wdata;
                    CFG_REG_NCO0_H: reg_nco0_h <= cfg_wdata;
                    CFG_REG_NCO1_L: reg_nco1_l <= cfg_wdata;
                    CFG_REG_NCO1_H: reg_nco1_h <= cfg_wdata;
                endcase
            end
        end
    end
end

assign igp_prg_data   = cfg_wdata[7:0];
assign igp_prg_strobe = cfg_wvalid && !rd_reg_update && (wr_addr == CFG_REG_DSP_LD);

assign cfg_rdata  = 0;
assign cfg_tx_rst = ddr_resete_cfg;

endmodule

`default_nettype wire
