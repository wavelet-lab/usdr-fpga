// SPDX-License-Identifier: CERN-OHL-P
//
// Copyright 2022-2024 Wavelet Lab
//
// USDR PROJECT
//
// Formal harness for axis_expand (SymbiYosys).
//
// Inputs are unconstrained except that rst is asserted in the first cycle
// (state and m_tx_tvalid have no power-up value). Black-box properties:
//   E1  no duplicate / extra output: m_tx_tvalid only while a complete,
//       not yet delivered group of EXPAND input words exists
//   E2  no loss: at most one complete group is pending, and a pending group
//       is presented (m_tx_tvalid)
//   E3  data: the output word is the pending group, first input word in the
//       least significant slice
//   E4  AXI-S master stability (valid/data held until accepted)
// Covers: two back-to-back output words, output held under back-pressure.
`default_nettype none

module fv_axis_expand #(
    parameter integer WIDTH  = 2,
    parameter integer EXPAND = 3
) (
    input  wire             clk,
    input  wire             rst,
    input  wire [WIDTH-1:0] s_rx_tdata,
    input  wire             s_rx_tvalid,
    input  wire             m_tx_tready
);

localparam integer OW = WIDTH * EXPAND;
localparam integer SW = (EXPAND > 1) ? $clog2(EXPAND) : 1;

wire          s_rx_tready;
wire [OW-1:0] m_tx_tdata;
wire          m_tx_tvalid;

axis_expand #(.WIDTH(WIDTH), .EXPAND(EXPAND)) dut (
    .clk(clk), .rst(rst),
    .s_rx_tdata(s_rx_tdata), .s_rx_tvalid(s_rx_tvalid), .s_rx_tready(s_rx_tready),
    .m_tx_tdata(m_tx_tdata), .m_tx_tvalid(m_tx_tvalid), .m_tx_tready(m_tx_tready)
);

`ifdef FORMAL
reg f_init = 1'b1;
always @(posedge clk) f_init <= 1'b0;
always @(*) if (f_init) assume(rst);

wire f_in_hs  = s_rx_tvalid && s_rx_tready;
wire f_out_hs = m_tx_tvalid && m_tx_tready;

// reference model: slot counter, partial group, last complete group
reg [SW-1:0] f_slot  = 0;
reg [OW-1:0] f_part  = 0;
reg [OW-1:0] f_word  = 0;
reg [2:0]    f_avail = 0;      // complete groups not yet delivered

wire f_group_done = f_in_hs && (f_slot == EXPAND - 1);

always @(posedge clk) begin
    if (rst) begin
        f_slot  <= 0;
        f_avail <= 0;
    end else begin
        if (f_in_hs) begin
            f_part[f_slot * WIDTH +: WIDTH] <= s_rx_tdata;
            f_slot <= (f_slot == EXPAND - 1) ? 0 : f_slot + 1'b1;
        end
        if (f_group_done) begin
            f_word <= f_part;
            f_word[(EXPAND - 1) * WIDTH +: WIDTH] <= s_rx_tdata;
        end
        if (f_group_done && !f_out_hs && f_avail != 3'd7)
            f_avail <= f_avail + 1'b1;
        else if (!f_group_done && f_out_hs && f_avail != 0)
            f_avail <= f_avail - 1'b1;
    end
end

reg f_past_valid = 1'b0;
always @(posedge clk) f_past_valid <= 1'b1;

always @(*) if (!f_init) begin
    // E1
    if (m_tx_tvalid)
        assert(f_avail != 0);
    // E2
    assert(f_avail <= 1);
    if (f_avail != 0)
        assert(m_tx_tvalid);
    // E3
    if (m_tx_tvalid)
        assert(m_tx_tdata == f_word);
end

// E4
always @(posedge clk)
    if (f_past_valid && !$past(f_init) && !$past(rst) && $past(m_tx_tvalid) && !$past(m_tx_tready)) begin
        assert(m_tx_tvalid);
        assert(m_tx_tdata == $past(m_tx_tdata));
    end

// covers
reg [1:0] f_outs = 0;
always @(posedge clk)
    if (rst) f_outs <= 0;
    else if (f_out_hs && f_outs != 2'd3) f_outs <= f_outs + 1'b1;

always @(posedge clk) if (!rst && !f_init) begin
    cover(f_outs == 2);
    cover(f_past_valid && $past(m_tx_tvalid && !m_tx_tready) && f_out_hs);
end
`endif

endmodule

`default_nettype wire
