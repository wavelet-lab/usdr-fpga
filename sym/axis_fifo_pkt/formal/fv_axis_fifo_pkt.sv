// SPDX-License-Identifier: CERN-OHL-P
//
// Copyright 2022-2024 Wavelet Lab
//
// USDR PROJECT
//
// Formal harness for axis_fifo_pkt (PASSTHROUGH = 0), SymbiYosys.
//
// Specification:
//   * store and forward: a packet (terminated by tlast) is only sent out once
//     it has been completely received ...
//   * ... except when the FIFO capacity is reached (ALLOW_ON_FULL = 1): then
//     the head packet starts streaming out so the FIFO never blocks
//   * AXI-Stream on both sides, data and tlast preserved, no loss/duplication
//
// All inputs (incl. rst) are unconstrained. Shadow model:
//   f_occ      words stored (writes - reads)
//   f_cpl      complete packets stored (input tlast beats - output tlast beats)
//   f_stream   the head packet is allowed to stream: the FIFO has been full
//              since it became the head packet
// Properties:
//   P1  store and forward: m_tx_tvalid only if f_cpl != 0, or (ALLOW_ON_FULL)
//       the FIFO is full / f_stream
//   P2  progress: when a complete packet is stored, or (ALLOW_ON_FULL) the FIFO
//       is full, m_tx_tvalid follows within PROGRESS_LAT cycles
//   P3  capacity / flags: f_occ <= DEEP + EXTRA_REG,
//       fifo_full == (f_occ == capacity), s_rx_tready == !fifo_full
//   P4  AXI-S master stability: valid/data/last held until accepted
//   P5  integrity: an arbitrary word index N leaves with the data and tlast it
//       was written with
//
// Property groups:
//   (none)      P1..P5, black-box (bounded use)
//   CHECK_IND   P1..P5 + inductive invariants on DUT internals (unbounded
//               k-induction). Probe wires are left undriven here and attached
//               by the .sby script with 'connect -nounset -set' after flatten.
//   COVER_HUGE  also cover a packet longer than the capacity being delivered
//               (ALLOW_ON_FULL; needs a ~3x capacity trace, small DEEP only)
`default_nettype none

module fv_axis_fifo_pkt #(
    parameter integer WIDTH         = 1,
    parameter integer DEEP          = 16,
    parameter integer EXTRA_REG     = 1,
    parameter integer ALLOW_ON_FULL = 1
) (
    input  wire             clk,
    input  wire             rst,
    input  wire [WIDTH-1:0] s_rx_tdata,
    input  wire             s_rx_tvalid,
    input  wire             s_rx_tlast,
    input  wire             m_tx_tready
);

localparam integer DEEP_BITS    = (DEEP <= 16) ? 4 : (DEEP <= 32) ? 5 : (DEEP <= 64) ? 6 : (DEEP <= 128) ? 7 : 8;
localparam integer CAPACITY     = DEEP + EXTRA_REG;
localparam integer USED_W       = DEEP_BITS + EXTRA_REG;
localparam integer CW           = DEEP_BITS + 2;
localparam integer FW           = WIDTH + 1;          // {tlast, data} as stored
localparam integer PROGRESS_LAT = 3;

wire              s_rx_tready;
wire [WIDTH-1:0]  m_tx_tdata;
wire              m_tx_tvalid;
wire              m_tx_tlast;
wire [USED_W-1:0] fifo_used;
wire              fifo_full;
wire              fifo_empty;

axis_fifo_pkt #(
    .WIDTH(WIDTH),
    .DEEP(DEEP),
    .EXTRA_REG(EXTRA_REG[0]),
    .PASSTHROUGH(1'b0),
    .ALLOW_ON_FULL(ALLOW_ON_FULL[0])
) dut (
    .clk(clk),
    .rst(rst),
    .s_rx_tdata(s_rx_tdata),
    .s_rx_tvalid(s_rx_tvalid),
    .s_rx_tlast(s_rx_tlast),
    .s_rx_tready(s_rx_tready),
    .m_tx_tdata(m_tx_tdata),
    .m_tx_tvalid(m_tx_tvalid),
    .m_tx_tlast(m_tx_tlast),
    .m_tx_tready(m_tx_tready),
    .fifo_used(fifo_used),
    .fifo_full(fifo_full),
    .fifo_empty(fifo_empty)
);

`ifdef FORMAL
// in_cnt / out_cnt / busy have no power-up value: start in reset
reg f_init = 1'b1;
always @(posedge clk) f_init <= 1'b0;
always @(*) if (f_init) assume(rst);

wire f_wr_hs = s_rx_tvalid && s_rx_tready;
wire f_rd_hs = m_tx_tvalid && m_tx_tready;

reg [CW-1:0] f_wr  = 0;
reg [CW-1:0] f_rd  = 0;
reg [CW-1:0] f_pin = 0;      // input tlast beats
reg [CW-1:0] f_pout = 0;     // output tlast beats
reg          f_stream = 1'b0;

wire [CW-1:0] f_occ = f_wr - f_rd;
wire [CW-1:0] f_cpl = f_pin - f_pout;
wire          f_full_now = (f_occ == CAPACITY);

always @(posedge clk)
    if (rst) begin
        f_wr     <= 0;
        f_rd     <= 0;
        f_pin    <= 0;
        f_pout   <= 0;
        f_stream <= 1'b0;
    end else begin
        if (f_wr_hs)               f_wr   <= f_wr + 1'b1;
        if (f_rd_hs)               f_rd   <= f_rd + 1'b1;
        if (f_wr_hs && s_rx_tlast) f_pin  <= f_pin + 1'b1;
        if (f_rd_hs && m_tx_tlast) f_pout <= f_pout + 1'b1;
        // head packet may stream once the FIFO filled up; a new head packet
        // starts after the current head's last beat
        f_stream <= ALLOW_ON_FULL && (f_stream || f_full_now) && !(f_rd_hs && m_tx_tlast);
    end

// tracked word
(* anyconst *) reg [CW-1:0] f_idx;
reg          f_seen = 1'b0;
reg [FW-1:0] f_data = 0;

always @(posedge clk)
    if (rst)
        f_seen <= 1'b0;
    else if (f_wr_hs && f_wr == f_idx) begin
        f_seen <= 1'b1;
        f_data <= {s_rx_tlast, s_rx_tdata};
    end

reg f_past_valid = 1'b0;
always @(posedge clk) f_past_valid <= 1'b1;

// cycles with something that must be forwarded but no valid
reg [3:0] f_stall = 0;
wire      f_must_send = (f_cpl != 0) || (ALLOW_ON_FULL && f_full_now);
always @(posedge clk)
    if (rst || !f_must_send || m_tx_tvalid)
        f_stall <= 0;
    else if (f_stall != 4'hf)
        f_stall <= f_stall + 1'b1;

always @(*) if (!f_init && !rst) begin
    // P1
    if (m_tx_tvalid)
        assert(f_cpl != 0 || (ALLOW_ON_FULL && (f_stream || f_full_now)));
    // P2
    assert(f_stall <= PROGRESS_LAT);
    // P3
    assert(f_occ <= CAPACITY);
    assert(fifo_full == f_full_now);
    assert(s_rx_tready == !fifo_full);
    assert(f_cpl <= f_occ);
    if (m_tx_tvalid)
        assert(f_occ != 0);
    // P5
    if (m_tx_tvalid && f_rd == f_idx) begin
        assert(f_seen);
        assert({m_tx_tlast, m_tx_tdata} == f_data);
    end
    if ((f_idx - f_rd) < f_occ)
        assert(f_seen);
end

// P4
always @(posedge clk)
    if (f_past_valid && !$past(f_init) && !$past(rst) && !rst && $past(m_tx_tvalid) && !$past(m_tx_tready)) begin
        assert(m_tx_tvalid);
        assert(m_tx_tdata == $past(m_tx_tdata));
        assert(m_tx_tlast == $past(m_tx_tlast));
    end

`ifdef CHECK_IND
// ---------------------------------------------------------------------------
// Internal probes, attached by the .sby script (see header)
// ---------------------------------------------------------------------------
localparam integer STAGES = (DEEP <= 32) ? 1 : (DEEP + 31) / 32;

wire [DEEP_BITS-1:0]       f_p_addr;      // dut.fifo.addr
wire                       f_p_empty;     // dut.fifo.empty
wire                       f_p_rvalid;    // dut.fifo.rvalid
wire [FW-1:0]              f_p_dataq;     // dut.fifo.srl.dataq_o_r
wire [32*STAGES*FW-1:0]    f_p_srl;       // SRL contents, stage s / bit i at [(s*FW + i)*32 +: 32]
wire [DEEP_BITS:0]         f_p_in_cnt;    // dut.genblk1.in_cnt
wire [DEEP_BITS:0]         f_p_out_cnt;   // dut.genblk1.out_cnt
wire                       f_p_send;      // dut.genblk1.send

function automatic [FW-1:0] srl_word;
    input [CW-1:0] p;
    integer i;
    begin
        for (i = 0; i < FW; i = i + 1)
            srl_word[i] = f_p_srl[((p >> 5) * FW + i) * 32 + (p & 31)];
    end
endfunction

wire [DEEP_BITS:0] f_srl_cnt = f_p_empty ? 0 : f_p_addr + 1'b1;
wire [CW-1:0]      f_pos     = f_wr - 1'b1 - f_idx;

// number of stored words carrying tlast (SRL fill + output register)
function automatic [CW-1:0] stored_lasts;
    input integer dummy;
    integer p;
    begin
        stored_lasts = (EXTRA_REG && f_p_rvalid && f_p_dataq[WIDTH]) ? 1 : 0;
        for (p = 0; p < DEEP; p = p + 1)
            if (p < f_srl_cnt && f_p_srl[((p >> 5) * FW + WIDTH) * 32 + (p & 31)])
                stored_lasts = stored_lasts + 1'b1;
    end
endfunction

always @(*) if (!f_init && !rst) begin
    // inner FIFO
    assert(f_p_addr < DEEP);
    if (f_p_empty)
        assert(f_p_addr == 0);
    assert(f_occ == f_srl_cnt + (EXTRA_REG ? f_p_rvalid : 1'b0));
    if (f_seen && f_pos < DEEP)
        assert(srl_word(f_pos) == f_data);
    if (f_pos < f_wr && f_pos < DEEP)
        assert(f_seen);
    if (EXTRA_REG && f_p_rvalid && f_rd == f_idx)
        assert(f_p_dataq == f_data);
    // packet counters and send permission
    assert(stored_lasts(0) == f_cpl);
    assert(f_p_in_cnt - f_p_out_cnt == f_cpl[DEEP_BITS:0]);
    assert(f_p_send == (f_cpl != 0 || f_stream));
end
`endif

// ---------------------------------------------------------------------------
// Covers
// ---------------------------------------------------------------------------
reg [CW-1:0] f_pkt_len = 0;      // length of the packet currently being written
reg          f_huge    = 1'b0;   // a packet longer than the capacity went through
always @(posedge clk)
    if (rst) begin
        f_pkt_len <= 0;
        f_huge    <= 1'b0;
    end else if (f_wr_hs) begin
        f_pkt_len <= s_rx_tlast ? 0 : f_pkt_len + 1'b1;
        if (s_rx_tlast && f_pkt_len >= CAPACITY)
            f_huge <= 1'b1;
    end

always @(posedge clk) if (!rst && !f_init) begin
    cover(f_full_now);                                        // capacity reached
    cover(f_cpl == 2 && m_tx_tvalid);                         // two packets queued
`ifdef COVER_HUGE
    // needs a trace of ~3x the capacity: only enabled for small DEEP
    if (ALLOW_ON_FULL)
        cover(f_huge && f_rd_hs && m_tx_tlast);               // huge packet delivered
`endif
    cover(f_pout == 3 && f_pin == 3 && f_occ == 0);           // 3 packets in and out
end
`endif

endmodule

`default_nettype wire
