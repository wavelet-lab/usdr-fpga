// SPDX-License-Identifier: CERN-OHL-P
//
// Copyright 2022-2024 Wavelet Lab
//
// USDR PROJECT
//
// Formal harness for axis_shrink (SymbiYosys).
//
// Assumptions: rst asserted in the first cycle (state has no power-up value);
// the source follows AXI-Stream (valid/data held until accepted) - required,
// the module forwards the input word combinationally while splitting it.
// Black-box properties (f_beat = beats already delivered of the current word):
//   S1  beats only with data: m_tx_tvalid == s_rx_tvalid
//   S2  data: beat f_beat carries slice f_beat of the input word, least
//       significant slice first
//   S3  input consumed exactly with its last beat:
//       s_rx_tready == (f_beat == SHRINK-1 && m_tx_tready)
//   S4  AXI-S master stability (valid/data held until accepted)
// Covers: two complete words, back-pressure in the middle of a word.
`default_nettype none

module fv_axis_shrink #(
    parameter integer OW     = 2,      // narrow (output) width
    parameter integer SHRINK = 3
) (
    input  wire                 clk,
    input  wire                 rst,
    input  wire [OW*SHRINK-1:0] s_rx_tdata,
    input  wire                 s_rx_tvalid,
    input  wire                 m_tx_tready
);

localparam integer WIDTH = OW * SHRINK;
localparam integer SW    = (SHRINK > 1) ? $clog2(SHRINK) : 1;

wire          s_rx_tready;
wire [OW-1:0] m_tx_tdata;
wire          m_tx_tvalid;

axis_shrink #(.WIDTH(WIDTH), .SHRINK(SHRINK)) dut (
    .clk(clk), .rst(rst),
    .s_rx_tdata(s_rx_tdata), .s_rx_tvalid(s_rx_tvalid), .s_rx_tready(s_rx_tready),
    .m_tx_tdata(m_tx_tdata), .m_tx_tvalid(m_tx_tvalid), .m_tx_tready(m_tx_tready)
);

`ifdef FORMAL
reg f_init = 1'b1;
always @(posedge clk) f_init <= 1'b0;
always @(*) if (f_init) assume(rst);

reg f_past_valid = 1'b0;
always @(posedge clk) f_past_valid <= 1'b1;

// AXI-S source
always @(posedge clk)
    if (f_past_valid && !$past(rst) && $past(s_rx_tvalid) && !$past(s_rx_tready)) begin
        assume(s_rx_tvalid);
        assume(s_rx_tdata == $past(s_rx_tdata));
    end

wire f_in_hs  = s_rx_tvalid && s_rx_tready;
wire f_out_hs = m_tx_tvalid && m_tx_tready;

reg [SW-1:0] f_beat = 0;
always @(posedge clk)
    if (rst)
        f_beat <= 0;
    else if (f_out_hs)
        f_beat <= (f_beat == SHRINK - 1) ? 0 : f_beat + 1'b1;

always @(*) if (!f_init) begin
    assert(f_beat < SHRINK);
    // S1
    assert(m_tx_tvalid == s_rx_tvalid);
    // S2
    if (m_tx_tvalid)
        assert(m_tx_tdata == s_rx_tdata[f_beat * OW +: OW]);
    // S3
    assert(s_rx_tready == (f_beat == SHRINK - 1 && m_tx_tready));
end

// S4
always @(posedge clk)
    if (f_past_valid && !$past(f_init) && !$past(rst) && $past(m_tx_tvalid) && !$past(m_tx_tready)) begin
        assert(m_tx_tvalid);
        assert(m_tx_tdata == $past(m_tx_tdata));
    end

// covers
reg [1:0] f_words = 0;
always @(posedge clk)
    if (rst) f_words <= 0;
    else if (f_in_hs && f_words != 2'd3) f_words <= f_words + 1'b1;

always @(posedge clk) if (!rst && !f_init) begin
    cover(f_words == 2);
    if (SHRINK > 1)
        cover(f_past_valid && f_beat == 1 && $past(m_tx_tvalid && !m_tx_tready) && f_out_hs);
end
`endif

endmodule

`default_nettype wire
