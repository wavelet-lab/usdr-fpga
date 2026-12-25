// SPDX-License-Identifier: CERN-OHL-P
//
// Copyright 2022-2024 Wavelet Lab
//
// USDR PROJECT
//
// Self-checking testbench for axis_fifo_pkt (PASSTHROUGH = 0), derived from
// tb_axis_fifo with packet traffic and packet-level checks.
//
// Specification checked every cycle:
//  * data, tlast and ordering against a reference queue
//  * store and forward: a word is only presented when its packet has been
//    completely received, or (ALLOW_ON_FULL) the FIFO has been full since that
//    packet became the head packet
//  * progress: a complete packet, or (ALLOW_ON_FULL) a full FIFO, makes
//    m_tx_tvalid rise within PROGRESS_LAT cycles - the FIFO never blocks
//  * AXI-S master stability (valid/data/last held until accepted)
//  * capacity / flags: occupancy <= DEEP + EXTRA_REG, fifo_full and
//    s_rx_tready consistent with occupancy, fifo_empty when empty
//
// Traffic phases (packet length distributions):
//  single    only 1-word packets (counter stress, capacity in packets)
//  small     1..4 words
//  medium    1..capacity words
//  edge      exactly capacity - 1, capacity, capacity + 1 words
//  huge      capacity + 1 .. 4 * capacity words (ALLOW_ON_FULL only: without
//            it a packet longer than the FIFO cannot complete, by design)
//  mixed     mostly small packets with occasional huge ones
// each with continuous, gappy and back-pressured sources/sinks.
`timescale 1ns / 1ps
`default_nettype none

module tb_axis_fifo_pkt;

parameter integer WIDTH         = 16;
parameter integer DEEP          = 16;
parameter integer EXTRA_REG     = 1;
parameter integer ALLOW_ON_FULL = 1;
parameter integer NUM_PKTS      = 400;       // packets per phase
parameter integer SEED          = 1;

localparam integer DEEP_BITS    = (DEEP <= 16) ? 4 : (DEEP <= 32) ? 5 : (DEEP <= 64) ? 6 : (DEEP <= 128) ? 7 : 8;
localparam integer CAPACITY     = DEEP + EXTRA_REG;
localparam integer USED_W       = DEEP_BITS + EXTRA_REG;
localparam integer PROGRESS_LAT = 3;
localparam integer QSIZE        = 1 << 20;

reg clk = 1'b0;
reg rst = 1'b1;
always #5 clk = ~clk;

reg  [WIDTH-1:0]  s_rx_tdata  = {WIDTH{1'b0}};
reg               s_rx_tvalid = 1'b0;
reg               s_rx_tlast  = 1'b0;
wire              s_rx_tready;
wire [WIDTH-1:0]  m_tx_tdata;
wire              m_tx_tvalid;
wire              m_tx_tlast;
reg               m_tx_tready = 1'b0;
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

// ---------------------------------------------------------------------------
// Reference queue of {tlast, data}
// ---------------------------------------------------------------------------
reg [WIDTH:0] q [0:QSIZE-1];
integer sent      = 0;     // words accepted
integer recv      = 0;     // words delivered
integer pkts_in   = 0;     // tlast beats accepted
integer pkts_out  = 0;     // tlast beats delivered
integer errors    = 0;
integer seed      = SEED;

task automatic fail;
    input [8*96-1:0] msg;
    begin
        errors = errors + 1;
        if (errors <= 20)
            $display("[%0t] ERROR: %0s (words in=%0d out=%0d, packets in=%0d out=%0d)",
                     $time, msg, sent, recv, pkts_in, pkts_out);
    end
endtask

function automatic integer rnd;
    input integer n;          // 0 .. n-1
    begin
        rnd = ($random(seed) & 32'h7fffffff) % n;
    end
endfunction

function automatic [WIDTH-1:0] make_word;
    input integer n;
    integer i;
    reg [31:0] h;
    begin
        h = n * 32'h9E3779B1 + 32'h7F4A7C15;
        for (i = 0; i < WIDTH; i = i + 1)
            make_word[i] = h[i % 32] ^ (i >= 32 ? n[i % 7] : 1'b0);
    end
endfunction

// ---------------------------------------------------------------------------
// Monitor (samples before the edge)
// ---------------------------------------------------------------------------
reg          prev_valid = 1'b0;
reg          prev_ready = 1'b0;
reg [WIDTH:0] prev_out;
reg          stream_ok = 1'b0;   // head packet allowed to stream (FIFO was full)
integer      stall     = 0;
integer      occ;
integer      cpl;
integer      max_occ   = 0;

always @(posedge clk) begin
    if (!rst) begin
        occ = sent - recv;
        cpl = pkts_in - pkts_out;
        if (occ > max_occ) max_occ = occ;

        if (occ < 0 || occ > CAPACITY)
            fail("occupancy out of range");
        if (fifo_full !== (occ == CAPACITY))
            fail("fifo_full mismatch");
        if (s_rx_tready !== !fifo_full)
            fail("s_rx_tready != !fifo_full");
        if (occ == 0 && fifo_empty !== 1'b1)
            fail("fifo_empty not set when empty");

        // store and forward
        if (m_tx_tvalid && !(cpl > 0 || (ALLOW_ON_FULL && (stream_ok || occ == CAPACITY))))
            fail("word presented before its packet was complete (FIFO not full)");
        if (m_tx_tvalid && occ == 0)
            fail("m_tx_tvalid with empty FIFO");

        // progress
        if ((cpl > 0 || (ALLOW_ON_FULL && occ == CAPACITY)) && !m_tx_tvalid)
            stall = stall + 1;
        else
            stall = 0;
        if (stall == PROGRESS_LAT + 1)
            fail("complete packet / full FIFO not forwarded (FIFO blocks)");

        // AXI-S stability
        if (prev_valid && !prev_ready && (!m_tx_tvalid || {m_tx_tlast, m_tx_tdata} !== prev_out))
            fail("AXI-S output not stable while stalled");
        if (m_tx_tvalid && ^{m_tx_tlast, m_tx_tdata} === 1'bx)
            fail("X on output while m_tx_tvalid");

        if (m_tx_tvalid && m_tx_tready) begin
            if (recv >= sent)
                fail("output without input");
            else if ({m_tx_tlast, m_tx_tdata} !== q[recv % QSIZE]) begin
                fail("data/tlast mismatch");
                if (errors <= 20)
                    $display("        expected %h got %h (word #%0d)", q[recv % QSIZE], {m_tx_tlast, m_tx_tdata}, recv);
            end
            recv = recv + 1;
            if (m_tx_tlast)
                pkts_out = pkts_out + 1;
        end
        if (s_rx_tvalid && s_rx_tready) begin
            q[sent % QSIZE] = {s_rx_tlast, s_rx_tdata};
            sent = sent + 1;
            if (s_rx_tlast)
                pkts_in = pkts_in + 1;
        end

        // streaming permission for the head packet, as in the formal model
        if (m_tx_tvalid && m_tx_tready && m_tx_tlast)
            stream_ok = 1'b0;
        else if (occ == CAPACITY)
            stream_ok = ALLOW_ON_FULL;

        prev_valid <= m_tx_tvalid;
        prev_ready <= m_tx_tready;
        prev_out   <= {m_tx_tlast, m_tx_tdata};
    end
end

// ---------------------------------------------------------------------------
// Packet source / sink
// ---------------------------------------------------------------------------
integer len_min   = 1;
integer len_max   = 1;
integer huge_pct  = 0;       // % of packets drawn from the huge range instead
integer src_prob  = 100;     // % chance to offer a word per cycle
integer sink_prob = 100;
integer pkt_limit = 0;       // stop after this many packets
reg     src_en    = 1'b0;
reg     sink_en   = 1'b0;
integer remaining = 0;       // words left in the packet being sent
integer pkts_gen  = 0;

reg s_rx_tready_q = 1'b0;
always @(posedge clk) s_rx_tready_q <= s_rx_tready;

function automatic integer pick_len;
    input integer dummy;
    begin
        if (huge_pct != 0 && rnd(100) < huge_pct)
            pick_len = CAPACITY + 1 + rnd(3 * CAPACITY);
        else
            pick_len = len_min + rnd(len_max - len_min + 1);
    end
endfunction

always @(posedge clk) begin
    #1;
    if (rst) begin
        s_rx_tvalid <= 1'b0;
        m_tx_tready <= 1'b0;
        remaining    = 0;
    end else begin
        if (!s_rx_tvalid || s_rx_tready_q) begin
            if (remaining == 0 && src_en && pkts_gen < pkt_limit) begin
                remaining = pick_len(0);
                pkts_gen  = pkts_gen + 1;
            end
            if (remaining != 0 && rnd(100) < src_prob) begin
                s_rx_tvalid <= 1'b1;
                s_rx_tdata  <= make_word(sent + (s_rx_tvalid && s_rx_tready_q ? 1 : 0));
                s_rx_tlast  <= (remaining == 1);
                remaining    = remaining - 1;
            end else begin
                s_rx_tvalid <= 1'b0;
                s_rx_tdata  <= {WIDTH{1'bx}};
                s_rx_tlast  <= 1'bx;
            end
        end
        m_tx_tready <= sink_en && rnd(100) < sink_prob;
    end
end

task automatic wait_clk;
    input integer n;
    integer i;
    begin
        for (i = 0; i < n; i = i + 1) @(posedge clk);
    end
endtask

task automatic run_phase;
    input [8*24-1:0] name;
    input integer    lmin;
    input integer    lmax;
    input integer    hpct;
    input integer    npkts;
    input integer    sp;
    input integer    kp;
    integer i, start_pkts;
    begin
        len_min   = lmin;
        len_max   = lmax;
        huge_pct  = hpct;
        src_prob  = sp;
        sink_prob = kp;
        start_pkts = pkts_in;
        pkt_limit = pkts_gen + npkts;
        src_en    = 1'b1;
        sink_en   = 1'b1;
        i = 0;
        while ((pkts_in < start_pkts + npkts || pkts_out < pkts_in) && i < npkts * (lmax + 4 * CAPACITY) * 60 + 2000) begin
            @(posedge clk);
            i = i + 1;
        end
        src_en = 1'b0;
        wait_clk(8);
        if (pkts_out != pkts_in || recv != sent)
            fail("phase did not drain");
        $display("[%0t] phase %0s done: packets %0d, words %0d, max occupancy %0d", $time, name, pkts_out, recv, max_occ);
    end
endtask

task automatic phase_set;
    input [8*24-1:0] name;
    input integer    lmin;
    input integer    lmax;
    input integer    hpct;
    begin
        run_phase(name, lmin, lmax, hpct, NUM_PKTS / 4, 100, 100);   // continuous
        run_phase(name, lmin, lmax, hpct, NUM_PKTS / 4,  50, 100);   // gappy source
        run_phase(name, lmin, lmax, hpct, NUM_PKTS / 4, 100,  30);   // back-pressure
        run_phase(name, lmin, lmax, hpct, NUM_PKTS / 4,  60,  60);
    end
endtask

initial begin
    if ($test$plusargs("vcd")) begin
        $dumpfile("tb_axis_fifo_pkt.vcd");
        $dumpvars(0, tb_axis_fifo_pkt);
    end
    wait_clk(4);
    @(posedge clk) #2 rst = 1'b0;
    wait_clk(4);

    // ---- corner case: fill with single-word packets while the sink is stalled
    len_min = 1; len_max = 1; huge_pct = 0; src_prob = 100;
    pkt_limit = pkts_gen + CAPACITY + 4;
    src_en = 1'b1; sink_en = 1'b0;
    wait_clk(CAPACITY * 2 + 16);
    src_en = 1'b0;
    if (pkts_in != CAPACITY)
        fail("capacity in single-word packets");
    sink_prob = 100; sink_en = 1'b1;
    run_phase("drain_single", 1, 1, 0, 0, 100, 100);

    // ---- corner case: a packet of exactly the capacity with a stalled sink
    len_min = CAPACITY; len_max = CAPACITY;
    pkt_limit = pkts_gen + 1;
    src_en = 1'b1; sink_en = 1'b0;
    wait_clk(CAPACITY * 2 + 16);
    src_en = 1'b0;
    if (pkts_in != pkts_out + 1 || !m_tx_tvalid)
        fail("capacity-sized packet not complete / not presented");
    sink_en = 1'b1;
    run_phase("drain_cap", 1, 1, 0, 0, 100, 100);

    phase_set("single", 1, 1, 0);
    phase_set("small", 1, 4, 0);
    phase_set("medium", 1, CAPACITY, 0);
    phase_set("edge", (CAPACITY > 1 ? CAPACITY - 1 : 1), CAPACITY, 0);
    if (ALLOW_ON_FULL) begin
        phase_set("edge_plus1", CAPACITY + 1, CAPACITY + 1, 0);
        phase_set("huge", 1, 1, 100);
        phase_set("mixed", 1, 4, 10);
    end

    $display("WIDTH=%0d DEEP=%0d EXTRA_REG=%0d ALLOW_ON_FULL=%0d words=%0d packets=%0d max_occ=%0d errors=%0d",
             WIDTH, DEEP, EXTRA_REG, ALLOW_ON_FULL, recv, pkts_out, max_occ, errors);
    if (errors == 0 && recv == sent && pkts_out == pkts_in)
        $display("PASS");
    else
        $display("FAIL");
    $finish;
end

initial begin
    #(1.0e3 * NUM_PKTS * (CAPACITY * 4 + 8) * 40);
    $display("FAIL: timeout (words in=%0d out=%0d, packets in=%0d out=%0d)", sent, recv, pkts_in, pkts_out);
    $finish;
end

endmodule

`default_nettype wire
