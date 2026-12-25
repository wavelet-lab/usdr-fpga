// SPDX-License-Identifier: CERN-OHL-P
//
// Copyright 2022-2024 Wavelet Lab
//
// USDR PROJECT
//
// Formal harness for axis_fifo_trd (SymbiYosys).
//
// Inputs are unconstrained (the upstream master is NOT assumed to follow
// AXI-S rules) except that rst is asserted in the first cycle; rst may be
// re-asserted at any time afterwards.
//
// A 2-entry reference queue (f_q0 head, f_q1, f_cnt) is advanced by the
// handshakes seen on the DUT ports. Properties (BYPASS = 0):
//   T1  occupancy never exceeds 2, and no word is accepted into a full queue
//       (no overwrite / no loss)
//   T2  m_tx_tvalid == (queue not empty): no spurious / duplicated output and
//       no word stuck inside while the output is idle (master-side deadlock)
//   T3  output data is the oldest accepted word (order and content preserved)
//   T4  s_rx_tready == (queue not full): never refuses a word while there is
//       room (slave-side deadlock), never accepts one without room
//   T5  AXI-S master rule: once m_tx_tvalid is high, m_tx_tvalid and
//       m_tx_tdata hold until the transfer completes
//   T6  s_rx_tready is registered: it does not depend combinationally on
//       s_rx_tvalid, s_rx_tdata or m_tx_tready (checked by the `comb` task,
//       which drives a second DUT copy with the same state and different
//       inputs in the same cycle; T1..T4 are disabled there so that T6
//       is checked on its own)
// LIVE (task `live`, bounded response proved as safety): if the sink never
//   stalls a valid word for more than F_STALL cycles, no queued word waits
//   more than F_STALL cycles and s_rx_tready is never low for more than
//   F_STALL + 1 cycles, i.e. the FIFO cannot deadlock.
//
// BYPASS = 1: the ports are wired through, checked for equality; the AXI-S
// master rule then holds iff the upstream master obeys it, so it is assumed.
`default_nettype none

module fv_axis_fifo_trd #(
    parameter integer WIDTH  = 4,
    parameter         BYPASS = 1'b0
) (
    input  wire             clk,
    input  wire             rst,
    input  wire [WIDTH-1:0] s_rx_tdata,
    input  wire             s_rx_tvalid,
    input  wire             m_tx_tready
);

wire             s_rx_tready;
wire [WIDTH-1:0] m_tx_tdata;
wire             m_tx_tvalid;

axis_fifo_trd #(.WIDTH(WIDTH), .BYPASS(BYPASS)) dut (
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

wire f_in_hs  = s_rx_tvalid && s_rx_tready;
wire f_out_hs = m_tx_tvalid && m_tx_tready;

// T5: AXI-S master stability on the output (both modes)
always @(posedge clk)
    if (f_past_valid && !$past(f_init) && !$past(rst) && !rst &&
        $past(m_tx_tvalid) && !$past(m_tx_tready)) begin
        assert(m_tx_tvalid);
        assert(m_tx_tdata == $past(m_tx_tdata));
    end

generate if (BYPASS) begin : g_bypass
    // upstream master obeys AXI-S
    always @(posedge clk)
        if (f_past_valid && !$past(rst) && !rst &&
            $past(s_rx_tvalid) && !$past(s_rx_tready)) begin
            assume(s_rx_tvalid);
            assume(s_rx_tdata == $past(s_rx_tdata));
        end

    always @(*) begin
        assert(m_tx_tvalid == s_rx_tvalid);
        assert(m_tx_tdata  == s_rx_tdata);
        assert(s_rx_tready == m_tx_tready);
    end
end else begin : g_fifo
    // reference queue
    reg [1:0]       f_cnt = 0;
    reg [WIDTH-1:0] f_q0  = 0;
    reg [WIDTH-1:0] f_q1  = 0;

    always @(posedge clk) begin
        if (rst) begin
            f_cnt <= 0;
        end else begin
            case ({f_in_hs, f_out_hs})
            2'b10: begin
                if (f_cnt == 0) f_q0 <= s_rx_tdata;
                else            f_q1 <= s_rx_tdata;
                if (f_cnt != 3) f_cnt <= f_cnt + 1'b1;
            end
            2'b01: begin
                f_q0 <= f_q1;
                if (f_cnt != 0) f_cnt <= f_cnt - 1'b1;
            end
            2'b11: begin
                if (f_cnt == 1) begin
                    f_q0 <= s_rx_tdata;
                end else begin
                    f_q0 <= f_q1;
                    f_q1 <= s_rx_tdata;
                end
            end
            default: ;
            endcase
        end
    end

`ifndef CHECK_COMB
    always @(*) if (!f_init && !rst) begin
        // T1
        assert(f_cnt <= 2);
        if (f_cnt == 2)
            assert(!f_in_hs || f_out_hs);
        // T2
        assert(m_tx_tvalid == (f_cnt != 0));
        // T3
        if (m_tx_tvalid)
            assert(m_tx_tdata == f_q0);
        // T4
        assert(s_rx_tready == (f_cnt != 2));
    end
`endif

`ifdef CHECK_LIVE
    // Bounded liveness. Fairness: the sink never stalls a valid word for
    // more than F_STALL consecutive cycles. Then no word waits longer than
    // F_STALL cycles at the output and s_rx_tready is never low for more
    // than F_STALL + 1 consecutive cycles (no deadlock, bounded latency).
    localparam integer F_STALL = 3;
    reg [3:0] f_stall = 0;   // m_tx_tvalid && !m_tx_tready
    reg [3:0] f_wait  = 0;   // word queued, not delivered
    reg [3:0] f_block = 0;   // s_rx_tready low
    always @(posedge clk) begin
        f_stall <= (rst || !m_tx_tvalid || m_tx_tready) ? 0 : (f_stall == 15 ? 15 : f_stall + 1'b1);
        f_wait  <= (rst || f_cnt == 0 || f_out_hs)      ? 0 : (f_wait  == 15 ? 15 : f_wait  + 1'b1);
        f_block <= (rst || s_rx_tready)                 ? 0 : (f_block == 15 ? 15 : f_block + 1'b1);
    end
    always @(*) if (!f_init) begin
        if (f_stall == F_STALL)
            assume(!m_tx_tvalid || m_tx_tready);
        if (!rst) begin
            assert(f_wait  <= F_STALL);
            assert(f_block <= F_STALL + 1);
        end
    end
`endif

    // covers
    reg [2:0] f_stream = 0;   // consecutive cycles with simultaneous in/out
    always @(posedge clk)
        if (rst || !(f_in_hs && f_out_hs)) f_stream <= 0;
        else if (f_stream != 3'd7)         f_stream <= f_stream + 1'b1;

    always @(posedge clk) if (!rst && !f_init) begin
        cover(f_cnt == 2);                                    // full, tready low
        cover(f_past_valid && $past(f_cnt == 2) && f_cnt == 0); // drained
        cover(f_stream == 4);                                 // full throughput
        cover(f_past_valid && $past(m_tx_tvalid && !m_tx_tready) && f_out_hs);
    end
end endgenerate

`ifdef CHECK_COMB
// (instantiated at module scope so that counterexample traces replay)
// T6: a second instance in the same state, fed with independent inputs,
// must present the same s_rx_tready in every cycle.
(* anyseq *) reg [WIDTH-1:0] f_alt_tdata;
(* anyseq *) reg             f_alt_tvalid;
(* anyseq *) reg             f_alt_tready;
wire             f_alt_s_rx_tready;
wire [WIDTH-1:0] f_alt_m_tx_tdata;
wire             f_alt_m_tx_tvalid;

axis_fifo_trd #(.WIDTH(WIDTH), .BYPASS(BYPASS)) dut_alt (
    .clk(clk), .rst(rst),
    .s_rx_tdata(f_alt_tdata), .s_rx_tvalid(f_alt_tvalid), .s_rx_tready(f_alt_s_rx_tready),
    .m_tx_tdata(f_alt_m_tx_tdata), .m_tx_tvalid(f_alt_m_tx_tvalid), .m_tx_tready(f_alt_tready)
);

// the copy gets the same inputs except in the cycle being checked
reg f_diverge = 1'b0;
(* anyseq *) reg f_pick;
always @(posedge clk) if (!f_init && f_pick) f_diverge <= 1'b1;
always @(*) if (!f_diverge && !(f_pick && !f_init)) begin
    assume(f_alt_tdata  == s_rx_tdata);
    assume(f_alt_tvalid == s_rx_tvalid);
    assume(f_alt_tready == m_tx_tready);
end
always @(*) if (!f_diverge && !f_init && !rst)
    assert(f_alt_s_rx_tready == s_rx_tready);
`endif
`endif

endmodule

`default_nettype wire
