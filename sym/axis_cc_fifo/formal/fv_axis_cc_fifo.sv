// SPDX-License-Identifier: CERN-OHL-P
//
// Copyright 2022-2024 Wavelet Lab
//
// USDR PROJECT
//
// Formal harness for axis_cc_fifo (SymbiYosys, multiclock on).
//
// rx_clk / tx_clk are completely unconstrained top-level inputs, so the solver
// explores every phase / frequency relationship between the two domains
// (including simultaneous edges and arbitrarily long stalls of either clock).
//
// Properties (black-box, no hierarchical references into the DUT):
//   A1  no overflow : words stored (written - read) never exceed the capacity
//   A2  no underflow: m_tx_tvalid is never asserted with nothing stored
//   A3  integrity   : an arbitrary ($anyconst) word index N comes out of the
//                     FIFO with exactly the data that was written as word N;
//                     together with A1/A2 this proves ordering and no
//                     loss / duplication
//   A4  AXI-S master: m_tx_tvalid/m_tx_tdata stable while stalled
//                     (only for configurations that promise it)
//   A5  liveness-ish: with words stored and the read side settled, the FIFO
//                     can't keep m_tx_tvalid low forever (bounded check)
//   C*  covers      : FIFO full, wrap-around of the RAM address, back-pressure
//
// Assumptions: both domains start in reset, each reset is held for at least
// two edges of its own clock, and resets are never re-asserted.
`default_nettype none

module fv_axis_cc_fifo #(
    parameter integer WIDTH               = 4,
    parameter integer DEEP                = 4,
    parameter integer DATA_PIPELINE       = 1,
    parameter integer RX_READY_PIPELINE   = 1,
    parameter integer RX_VALID_PIPELINE_S = 0
) (
    input  wire             rx_clk,
    input  wire             rx_rst,
    input  wire [WIDTH-1:0] s_rx_tdata,
    input  wire             s_rx_tvalid,

    input  wire             tx_clk,
    input  wire             tx_rst,
    input  wire             m_tx_tready
);

localparam integer DEEP_BITS   = $clog2(DEEP);
localparam integer CW          = DEEP_BITS + 4;            // shadow counter width
localparam integer RAM_DEPTH   = 1 << DEEP_BITS;           // DEEP is rounded up to 2**n
localparam integer CAPACITY    = RAM_DEPTH + DATA_PIPELINE; // RAM + output register
localparam         AXIS_STRICT = (DATA_PIPELINE != 0) || (RX_VALID_PIPELINE_S == 0);
// RX_VALID_PIPELINE_S only reports valid with >= 2 words stored
localparam integer MIN_VISIBLE = (RX_VALID_PIPELINE_S != 0) ? 2 : 1;

wire             s_rx_tready;
wire [WIDTH-1:0] m_tx_tdata;
wire             m_tx_tvalid;

axis_cc_fifo #(
    .WIDTH(WIDTH),
    .DEEP(DEEP),
    .ASYNC_RESET(0),
    .DATA_PIPELINE(DATA_PIPELINE),
    .RX_READY_PIPELINE(RX_READY_PIPELINE[0]),
    .RX_VALID_PIPELINE_S(RX_VALID_PIPELINE_S[0])
) dut (
    .rx_clk(rx_clk),
    .rx_rst(rx_rst),
    .s_rx_tdata(s_rx_tdata),
    .s_rx_tvalid(s_rx_tvalid),
    .s_rx_tready(s_rx_tready),

    .tx_clk(tx_clk),
    .tx_rst(tx_rst),
    .m_tx_tdata(m_tx_tdata),
    .m_tx_tvalid(m_tx_tvalid),
    .m_tx_tready(m_tx_tready)
);

`ifdef FORMAL
(* gclk *) reg f_gclk;

// ---------------------------------------------------------------------------
// Reset sequencing
// ---------------------------------------------------------------------------
reg       f_init = 1'b1;
reg [1:0] f_rx_rst_edges = 2'd0;
reg [1:0] f_tx_rst_edges = 2'd0;

always @(posedge f_gclk) f_init <= 1'b0;

always @(posedge rx_clk) if (rx_rst && f_rx_rst_edges != 2'd3) f_rx_rst_edges <= f_rx_rst_edges + 1'b1;
always @(posedge tx_clk) if (tx_rst && f_tx_rst_edges != 2'd3) f_tx_rst_edges <= f_tx_rst_edges + 1'b1;

wire f_reset_done = (f_rx_rst_edges >= 2) && (f_tx_rst_edges >= 2);

always @(*) begin
    if (f_init) begin
        assume(rx_rst);
        assume(tx_rst);
    end
    // keep both domains in reset until each saw two edges of its clock
    if (!f_reset_done) begin
        assume(rx_rst);
        assume(tx_rst);
    end
end

// never re-assert reset
always @(posedge f_gclk) begin
    if (!f_init && !$past(rx_rst)) assume(!rx_rst);
    if (!f_init && !$past(tx_rst)) assume(!tx_rst);
end

wire f_active = !rx_rst && !tx_rst;

// ---------------------------------------------------------------------------
// Shadow transfer counters
// ---------------------------------------------------------------------------
reg [CW-1:0] f_wr = {CW{1'b0}};
reg [CW-1:0] f_rd = {CW{1'b0}};

always @(posedge rx_clk)
    if (rx_rst)                          f_wr <= {CW{1'b0}};
    else if (s_rx_tvalid && s_rx_tready) f_wr <= f_wr + 1'b1;

always @(posedge tx_clk)
    if (tx_rst)                          f_rd <= {CW{1'b0}};
    else if (m_tx_tvalid && m_tx_tready) f_rd <= f_rd + 1'b1;

wire [CW-1:0] f_used = f_wr - f_rd;

// ---------------------------------------------------------------------------
// Tracked word
// ---------------------------------------------------------------------------
(* anyconst *) reg [CW-1:0] f_idx;
reg             f_wr_seen = 1'b0;
reg [WIDTH-1:0] f_wr_data;

always @(posedge rx_clk)
    if (rx_rst)
        f_wr_seen <= 1'b0;
    else if (s_rx_tvalid && s_rx_tready && f_wr == f_idx) begin
        f_wr_seen <= 1'b1;
        f_wr_data <= s_rx_tdata;
    end

// tracked word is "in the FIFO" when idx in [f_rd, f_wr)
wire f_idx_stored = (f_idx - f_rd) < f_used;

// ---------------------------------------------------------------------------
// Assertions
// ---------------------------------------------------------------------------
always @(*) begin
    if (f_active) begin
        // A1: never more words stored than the FIFO can hold
        assert(f_used <= CAPACITY);

        // A2: nothing stored -> nothing presented
        if (f_used == 0)
            assert(!m_tx_tvalid);

        // A3: the head of the FIFO is word #f_rd; if that is the tracked word
        //     it must carry the data written for it
        if (m_tx_tvalid && f_rd == f_idx) begin
            assert(f_wr_seen);
            assert(m_tx_tdata == f_wr_data);
        end

        // A3 helper: a stored tracked word has really been written
        if (f_idx_stored)
            assert(f_wr_seen);
    end
end

// A4: AXI-S master stability (sampled on tx_clk)
reg             f_tx_past = 1'b0;
reg             f_tx_pvalid;
reg             f_tx_pready;
reg [WIDTH-1:0] f_tx_pdata;

always @(posedge tx_clk) begin
    f_tx_past   <= !tx_rst;
    f_tx_pvalid <= m_tx_tvalid;
    f_tx_pready <= m_tx_tready;
    f_tx_pdata  <= m_tx_tdata;
end

generate if (AXIS_STRICT) begin : g_axis_strict
    always @(*)
        if (!tx_rst && f_tx_past && f_tx_pvalid && !f_tx_pready) begin
            assert(m_tx_tvalid);
            assert(m_tx_tdata == f_tx_pdata);
        end
end endgenerate

// A5: bounded progress. Count tx edges during which enough words have been
// stored (from the tx side's point of view) and valid is still low; the
// pointer synchronisers need at most a few edges, so a long wait is a bug.
//
// The clocks are unconstrained, so either one may stop forever, and then the
// other domain legitimately never sees the update. Only count "fair" edges:
// an edge of this clock preceded by at least one edge of the other clock since
// this clock's previous edge. Safety properties above stay unconstrained.
localparam integer SYNC_EDGES = 6;

reg f_rx_tog = 1'b0, f_tx_tog = 1'b0;      // toggle on every edge
reg f_rx_tog_seen = 1'b0;                  // f_rx_tog as last seen by tx_clk
reg f_tx_tog_seen = 1'b0;                  // f_tx_tog as last seen by rx_clk
always @(posedge rx_clk) begin f_rx_tog <= !f_rx_tog; f_tx_tog_seen <= f_tx_tog; end
always @(posedge tx_clk) begin f_tx_tog <= !f_tx_tog; f_rx_tog_seen <= f_rx_tog; end
wire f_rx_fair = (f_tx_tog != f_tx_tog_seen);   // tx ticked since last rx edge
wire f_tx_fair = (f_rx_tog != f_rx_tog_seen);   // rx ticked since last tx edge

reg [3:0] f_tx_wait = 4'd0;

always @(posedge tx_clk)
    if (tx_rst || m_tx_tvalid || !f_active || f_used < MIN_VISIBLE)
        f_tx_wait <= 4'd0;
    else if (f_tx_fair && f_tx_wait != 4'hf)
        f_tx_wait <= f_tx_wait + 1'b1;

always @(*)
    if (f_active)
        assert(f_tx_wait <= SYNC_EDGES);

// Same on the write side: if the FIFO has room and the read side has been
// drained, s_rx_tready must come back.
reg [3:0] f_rx_wait = 4'd0;

always @(posedge rx_clk)
    if (rx_rst || s_rx_tready || !f_active || f_used != 0)
        f_rx_wait <= 4'd0;
    else if (f_rx_fair && f_rx_wait != 4'hf)
        f_rx_wait <= f_rx_wait + 1'b1;

always @(*)
    if (f_active)
        assert(f_rx_wait <= SYNC_EDGES);

// ---------------------------------------------------------------------------
// Covers
// ---------------------------------------------------------------------------
always @(*) if (f_active) begin
    cover(f_used == CAPACITY);                                // completely full
    cover(f_active && !s_rx_tready && f_used == CAPACITY);    // back-pressure
    cover(m_tx_tvalid && m_tx_tready && f_rd == RAM_DEPTH + 1); // RAM pointer wrapped
    cover(f_wr_seen && m_tx_tvalid && m_tx_tready && f_rd == f_idx && f_idx == RAM_DEPTH);
end
`endif

endmodule

`default_nettype wire
