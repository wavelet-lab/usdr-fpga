// SPDX-License-Identifier: CERN-OHL-P
//
// Copyright 2022-2025 Wavelet Lab
//
// USDR PROJECT
//
// Formal harness for data_compacter (SymbiYosys).
//
// Assumptions:
//   * rst asserted in the first cycle (state has no power-up value)
//   * the source follows AXI-Stream (valid/data/tag/last held until accepted)
//   * cfg_compact <= log2(CH_COUNT) and changes only while rst is asserted
//     (in fe_ext_rx it is written while the burster is held in reset)
//
// Reference model (spec, independent of the RTL masks): with K = 2^cfg_compact,
// input word s of a group fills lanes i with i / K == s; a group is closed
// after CH_COUNT / K words or by s_in_last. A closed group is presented in the
// next cycle and held until accepted.
//
// Properties:
//   P1  s_in_ready == m_out_ready
//   P2  m_out_valid == model output valid (one-cycle latency, no spurious or
//       lost words, no overrun of the single output register)
//   P3  m_out_keep == lanes written in the group (contiguous from lane 0,
//       all ones for a full group)
//   P4  m_out_data lanes with keep == input data of the word that owns them
//   P5  m_out_last / m_out_tag == those of the closing input word
//   P6  AXI-S master stability (valid, keep, last, tag, kept data held while
//       stalled) - implied by P2..P5, asserted explicitly
// Covers: a full group in the narrowest mode, a group closed early by last,
// back-pressure on a valid output, two back-to-back groups.
`default_nettype none

module fv_data_compacter #(
    parameter integer DATA_WIDTH = 3,
    parameter integer CH_COUNT   = 4,
    parameter integer TAG_WIDTH  = 1
) (
    input  wire                           clk,
    input  wire                           rst,
    input  wire [$clog2(CH_COUNT)-1:0]    cfg_compact,
    input  wire [CH_COUNT*DATA_WIDTH-1:0] s_in_data,
    input  wire [TAG_WIDTH-1:0]           s_in_tag,
    input  wire                           s_in_valid,
    input  wire                           s_in_last,
    input  wire                           m_out_ready
);

localparam integer C_WIDTH = $clog2(CH_COUNT);
localparam integer W       = CH_COUNT * DATA_WIDTH;

wire                 s_in_ready;
wire [W-1:0]         m_out_data;
wire [TAG_WIDTH-1:0] m_out_tag;
wire                 m_out_valid;
wire                 m_out_last;
wire [CH_COUNT-1:0]  m_out_keep;

data_compacter #(.DATA_WIDTH(DATA_WIDTH), .CH_COUNT(CH_COUNT), .TAG_WIDTH(TAG_WIDTH)) dut (
    .rst(rst), .clk(clk),
    .cfg_compact(cfg_compact),
    .s_in_data(s_in_data), .s_in_tag(s_in_tag), .s_in_valid(s_in_valid),
    .s_in_last(s_in_last), .s_in_ready(s_in_ready),
    .m_out_data(m_out_data), .m_out_tag(m_out_tag), .m_out_valid(m_out_valid),
    .m_out_last(m_out_last), .m_out_keep(m_out_keep), .m_out_ready(m_out_ready)
);

`ifdef FORMAL
reg f_init = 1'b1;
always @(posedge clk) f_init <= 1'b0;
always @(*) if (f_init) assume(rst);

reg f_past_valid = 1'b0;
always @(posedge clk) f_past_valid <= 1'b1;

// configuration
always @(*) assume(cfg_compact <= C_WIDTH);
always @(posedge clk)
    if (f_past_valid && !rst)
        assume($stable(cfg_compact));

// AXI-S source
always @(posedge clk)
    if (f_past_valid && !$past(rst) && $past(s_in_valid) && !$past(s_in_ready)) begin
        assume(s_in_valid);
        assume(s_in_data == $past(s_in_data));
        assume(s_in_tag  == $past(s_in_tag));
        assume(s_in_last == $past(s_in_last));
    end

wire f_in_hs  = s_in_valid && s_in_ready;
wire f_out_hs = m_out_valid && m_out_ready;

// ---------------------------------------------------------------------------
// Reference model
// ---------------------------------------------------------------------------
reg  [C_WIDTH:0]     f_stage;      // words accepted in the open group
reg  [W-1:0]         f_acc_data;
reg  [CH_COUNT-1:0]  f_acc_keep;

reg                  f_exp_valid;
reg  [W-1:0]         f_exp_data;
reg  [CH_COUNT-1:0]  f_exp_keep;
reg                  f_exp_last;
reg  [TAG_WIDTH-1:0] f_exp_tag;

wire [C_WIDTH:0]     f_nwords = CH_COUNT >> cfg_compact;
wire                 f_close  = (f_stage == f_nwords - 1) || s_in_last;

// lanes owned by the current input word: lane / K == f_stage
reg  [CH_COUNT-1:0]  f_own;
reg  [W-1:0]         f_nxt_data;
integer              f_i;
always @(*) begin
    f_nxt_data = f_acc_data;
    for (f_i = 0; f_i < CH_COUNT; f_i = f_i + 1) begin
        f_own[f_i] = ((f_i >> cfg_compact) == f_stage);
        if (f_own[f_i])
            f_nxt_data[f_i * DATA_WIDTH +: DATA_WIDTH] = s_in_data[f_i * DATA_WIDTH +: DATA_WIDTH];
    end
end

always @(posedge clk) begin
    if (rst) begin
        f_stage     <= 0;
        f_acc_keep  <= 0;
        f_exp_valid <= 1'b0;
    end else begin
        if (f_out_hs)
            f_exp_valid <= 1'b0;

        if (f_in_hs) begin
            if (f_close) begin
                f_stage     <= 0;
                f_acc_keep  <= 0;
                f_exp_valid <= 1'b1;
                f_exp_data  <= f_nxt_data;
                f_exp_keep  <= f_acc_keep | f_own;
                f_exp_last  <= s_in_last;
                f_exp_tag   <= s_in_tag;
            end else begin
                f_stage     <= f_stage + 1'b1;
                f_acc_keep  <= f_acc_keep | f_own;
                f_acc_data  <= f_nxt_data;
            end
        end
    end
end

// ---------------------------------------------------------------------------
// Properties
// ---------------------------------------------------------------------------
integer f_l;
always @(*) if (!f_init && !rst) begin
    // model sanity
    assert(f_stage < f_nwords);
    // P1
    assert(s_in_ready == m_out_ready);
    // single output register: a new group never closes over a stalled one
    if (f_in_hs && f_close)
        assert(!f_exp_valid || m_out_ready);
    // P2
    assert(m_out_valid == f_exp_valid);
    if (m_out_valid) begin
        // P3
        assert(m_out_keep == f_exp_keep);
        // P5
        assert(m_out_last == f_exp_last);
        assert(m_out_tag  == f_exp_tag);
        // P4
        for (f_l = 0; f_l < CH_COUNT; f_l = f_l + 1)
            if (f_exp_keep[f_l])
                assert(m_out_data[f_l * DATA_WIDTH +: DATA_WIDTH] == f_exp_data[f_l * DATA_WIDTH +: DATA_WIDTH]);
    end
end

// P6
integer f_s;
always @(posedge clk)
    if (f_past_valid && !$past(f_init) && !$past(rst) && !rst &&
        $past(m_out_valid) && !$past(m_out_ready)) begin
        assert(m_out_valid);
        assert($stable(m_out_keep));
        assert($stable(m_out_last));
        assert($stable(m_out_tag));
        for (f_s = 0; f_s < CH_COUNT; f_s = f_s + 1)
            if (m_out_keep[f_s])
                assert($stable(m_out_data[f_s * DATA_WIDTH +: DATA_WIDTH]));
    end

// ---------------------------------------------------------------------------
// Covers
// ---------------------------------------------------------------------------
reg [1:0] f_words = 0;
always @(posedge clk)
    if (rst) f_words <= 0;
    else if (f_out_hs && f_words != 2'd3) f_words <= f_words + 1'b1;

always @(posedge clk) if (!rst && !f_init) begin
    // full group, narrowest mode (CH_COUNT words merged)
    cover(f_out_hs && cfg_compact == 0 && &m_out_keep);
    // group closed early by last
    cover(f_out_hs && m_out_last && !m_out_keep[CH_COUNT-1]);
    // stall on a valid output, then accepted
    cover(f_past_valid && $past(m_out_valid && !m_out_ready) && f_out_hs);
    // two groups delivered
    cover(f_words == 2);
end
`endif

endmodule

`default_nettype wire
