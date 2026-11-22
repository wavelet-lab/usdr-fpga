// SPDX-License-Identifier: CERN-OHL-P
//
// Copyright 2022-2024 Wavelet Lab
//
// USDR PROJECT
//
// Formal harness for axis_fifo (SymbiYosys).
//
// All inputs are unconstrained, including rst (reset may hit at any time).
// Black-box properties, no hierarchical references into the DUT:
//   A1  occupancy (writes - reads) never exceeds DEEP + EXTRA_REG
//   A2  fifo_full  == (occupancy == capacity), s_rx_tready == !fifo_full
//   A3  fifo_empty == (occupancy == 0)
//   A4  no underflow: m_tx_tvalid only with data
//   A8  throughput: data stored but m_tx_tvalid low is only allowed with
//       EXTRA_REG, for a single word written in the previous cycle (output
//       register fill latency). With s_rx_tready == !fifo_full (A2) this
//       means one word per cycle whenever source and sink allow it.
//   A5  fifo_used == 0 when empty, else in [occupancy - USED_TOL, occupancy]
//   A6  AXI-S master: m_tx_tvalid / m_tx_tdata stable while stalled
//   A7  integrity: an arbitrary ($anyconst) word index N leaves the FIFO with
//       exactly the data written as word N (with A1..A4: ordering, no loss or
//       duplication)
//
// Property groups (define one per run, covers are always present):
//   CHECK_CTRL  A1..A6, A8  (independent of SRL contents, unbounded proof)
//   CHECK_DATA  A7          tracked word only, black-box (bounded use only;
//                           practical up to DEEP=16, use CHECK_IND instead)
//   CHECK_IND   A1..A8      unbounded k-induction proof of everything,
//                           strengthened with invariants on DUT internals
//                           (see "Internal probes" below)
`default_nettype none

module fv_axis_fifo #(
    parameter integer WIDTH           = 1,
    parameter integer DEEP            = 16,
    parameter integer EXTRA_REG       = 1,
    parameter integer FIFO_USED_EXACT = 1
) (
    input  wire             clk,
    input  wire             rst,
    input  wire [WIDTH-1:0] s_rx_tdata,
    input  wire             s_rx_tvalid,
    input  wire             m_tx_tready
);

localparam integer DEEP_BITS = (DEEP <= 16) ? 4 : (DEEP <= 32) ? 5 : (DEEP <= 64) ? 6 : (DEEP <= 128) ? 7 : 8;
localparam integer CAPACITY  = DEEP + EXTRA_REG;
localparam integer USED_W    = DEEP_BITS + EXTRA_REG;
localparam integer USED_TOL  = (EXTRA_REG && !FIFO_USED_EXACT) ? 2 : 1;
localparam integer CW        = DEEP_BITS + 2;           // shadow counter width

wire              s_rx_tready;
wire [WIDTH-1:0]  m_tx_tdata;
wire              m_tx_tvalid;
wire [USED_W-1:0] fifo_used;
wire              fifo_full;
wire              fifo_empty;

axis_fifo #(
    .WIDTH(WIDTH),
    .DEEP(DEEP),
    .EXTRA_REG(EXTRA_REG[0]),
    .FIFO_USED_EXACT(FIFO_USED_EXACT[0])
) dut (
    .clk(clk),
    .rst(rst),
    .s_rx_tdata(s_rx_tdata),
    .s_rx_tvalid(s_rx_tvalid),
    .s_rx_tready(s_rx_tready),
    .m_tx_tdata(m_tx_tdata),
    .m_tx_tvalid(m_tx_tvalid),
    .m_tx_tready(m_tx_tready),
    .fifo_used(fifo_used),
    .fifo_full(fifo_full),
    .fifo_empty(fifo_empty)
);

`ifdef FORMAL
// ---------------------------------------------------------------------------
// Shadow counters (power-up values match the DUT's register initialisers)
// ---------------------------------------------------------------------------
reg [CW-1:0] f_wr = 0;
reg [CW-1:0] f_rd = 0;

wire f_wr_hs = s_rx_tvalid && s_rx_tready;
wire f_rd_hs = m_tx_tvalid && m_tx_tready;

always @(posedge clk)
    if (rst) begin
        f_wr <= 0;
        f_rd <= 0;
    end else begin
        if (f_wr_hs) f_wr <= f_wr + 1'b1;
        if (f_rd_hs) f_rd <= f_rd + 1'b1;
    end

wire [CW-1:0] f_occ = f_wr - f_rd;

// ---------------------------------------------------------------------------
// Tracked word
// ---------------------------------------------------------------------------
(* anyconst *) reg [CW-1:0] f_idx;
reg             f_seen = 1'b0;
reg [WIDTH-1:0] f_data = 0;

always @(posedge clk)
    if (rst)
        f_seen <= 1'b0;
    else if (f_wr_hs && f_wr == f_idx) begin
        f_seen <= 1'b1;
        f_data <= s_rx_tdata;
    end

// ---------------------------------------------------------------------------
// Assertions
// ---------------------------------------------------------------------------
reg f_past_valid = 1'b0;
reg f_past_rst   = 1'b1;
reg f_past_wr    = 1'b0;

always @(posedge clk) begin
    f_past_valid <= 1'b1;
    f_past_rst   <= rst;
    f_past_wr    <= !rst && f_wr_hs;
end

`ifdef CHECK_IND
  `define CHECK_CTRL_ASSERTS
  `define CHECK_DATA_ASSERTS
`endif
`ifdef CHECK_CTRL
  `define CHECK_CTRL_ASSERTS
`endif
`ifdef CHECK_DATA
  `define CHECK_DATA_ASSERTS
`endif

`ifdef CHECK_CTRL_ASSERTS
always @(*) begin
    // A1
    assert(f_occ <= CAPACITY);
    // A2
    assert(fifo_full == (f_occ == CAPACITY));
    assert(s_rx_tready == !fifo_full);
    // A3
    assert(fifo_empty == (f_occ == 0));
    // A4
    if (m_tx_tvalid)
        assert(f_occ != 0);
    // A8
    if (f_occ != 0 && !m_tx_tvalid) begin
        assert(EXTRA_REG);
        assert(f_occ == 1);
        assert(f_past_valid && !f_past_rst && f_past_wr);
    end
    // A5
    if (f_occ == 0)
        assert(fifo_used == 0);
    else
        assert(fifo_used <= f_occ && fifo_used + USED_TOL >= f_occ);
end

// A6
always @(posedge clk)
    if (f_past_valid && !$past(rst) && $past(m_tx_tvalid) && !$past(m_tx_tready)) begin
        assert(m_tx_tvalid);
        assert(m_tx_tdata == $past(m_tx_tdata));
    end
`endif

`ifdef CHECK_DATA_ASSERTS
always @(*) begin
    // A7: head of the FIFO is word #f_rd
    if (m_tx_tvalid && f_rd == f_idx) begin
        assert(f_seen);
        assert(m_tx_tdata == f_data);
    end
    // A7 helper: a stored tracked word has been written
    if ((f_idx - f_rd) < f_occ)
        assert(f_seen);
end
`endif

`ifdef CHECK_IND
// ---------------------------------------------------------------------------
// Internal probes (CHECK_IND only)
//
// These wires are deliberately left undriven here. The .sby script flattens
// the design and attaches them to the DUT internals with
// 'connect -set <probe> <flattened name>' (open-source Yosys does not resolve
// hierarchical references), see gen_sby.py:
//   f_p_addr / f_p_empty / f_p_rvalid  <- dut.addr / dut.empty / dut.rvalid
//   f_p_dataq                          <- dut.srl.dataq_o_r (output register)
//   f_p_srl[(s*WIDTH + i)*32 +: 32]    <- contents of SRL stage s, data bit i
//                                         (bit k = SRL position 32*s + k)
// ---------------------------------------------------------------------------
localparam integer STAGES = (DEEP <= 32) ? 1 : (DEEP + 31) / 32;

wire [DEEP_BITS-1:0]          f_p_addr;
wire                          f_p_empty;
wire                          f_p_rvalid;
wire [WIDTH-1:0]              f_p_dataq;
wire [32*STAGES*WIDTH-1:0]    f_p_srl;

// word stored at SRL position p (0 = newest)
function automatic [WIDTH-1:0] srl_word;
    input [CW-1:0] p;
    integer i;
    begin
        for (i = 0; i < WIDTH; i = i + 1)
            srl_word[i] = f_p_srl[((p >> 5) * WIDTH + i) * 32 + (p & 31)];
    end
endfunction

wire [DEEP_BITS:0] f_srl_cnt = f_p_empty ? 0 : f_p_addr + 1'b1;
wire [CW-1:0]      f_pos     = f_wr - 1'b1 - f_idx;   // SRL position of the tracked word

always @(*) begin
    // control state <-> occupancy
    assert(f_p_addr < DEEP);
    if (f_p_empty)
        assert(f_p_addr == 0);
    assert(f_occ == f_srl_cnt + (EXTRA_REG ? f_p_rvalid : 1'b0));
    if (EXTRA_REG)
        assert(m_tx_tvalid == f_p_rvalid);
    else
        assert(m_tx_tvalid == !f_p_empty);

    // the tracked word, while still inside the SRL depth, sits at f_pos
    if (f_seen && f_pos < DEEP)
        assert(srl_word(f_pos) == f_data);
    // a tracked word that is inside the SRL depth has been written
    if (f_wr != 0 && f_pos < f_wr && f_pos < DEEP)
        assert(f_seen);
    // with EXTRA_REG the output register holds the head word
    if (EXTRA_REG && f_p_rvalid && f_rd == f_idx)
        assert(f_p_dataq == f_data);
end
`endif


// ---------------------------------------------------------------------------
// Covers
// ---------------------------------------------------------------------------
always @(posedge clk) if (!rst) begin
    cover(fifo_full);                                       // completely full
    cover(f_past_valid && $past(fifo_full) && !fifo_full);  // leave full
    cover(f_rd == CAPACITY + 1 && m_tx_tvalid);             // wrapped through every stage
end
`endif

endmodule

`default_nettype wire
