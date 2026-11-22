// SPDX-License-Identifier: CERN-OHL-P
//
// Copyright 2022-2024 Wavelet Lab
//
// USDR PROJECT
//
// Self-checking testbench for axis_fifo (single clock, SRL based).
//
// Checks performed every cycle:
//  * data integrity / ordering against a reference queue
//  * no X on m_tx_tdata while m_tx_tvalid
//  * AXI-Stream master stability (valid/data held until accepted)
//  * no overflow / underflow
//  * fifo_full  == (occupancy == CAPACITY) and s_rx_tready == !fifo_full
//  * fifo_empty == (occupancy == 0)
//  * m_tx_tvalid only with data; with EXTRA_REG the output register may lag a
//    new word by at most one cycle
//  * fifo_used == 0 when empty, else within [occupancy - USED_TOL, occupancy].
//    fifo_used = srl_addr (+ rvalid), where srl_addr is the SRL fill minus one,
//    so it under-reports by one while the SRL holds data (by two with
//    EXTRA_REG && !FIFO_USED_EXACT).
// plus: capacity with a stalled sink == DEEP + EXTRA_REG and full drain.
`timescale 1ns / 1ps
`default_nettype none

module tb_axis_fifo;

parameter integer WIDTH           = 16;
parameter integer DEEP            = 32;
parameter integer EXTRA_REG       = 1;
parameter integer FIFO_USED_EXACT = 1;
parameter integer NUM_WORDS       = 20000;
parameter integer SEED            = 1;

localparam integer DEEP_BITS = (DEEP <= 16) ? 4 : (DEEP <= 32) ? 5 : (DEEP <= 64) ? 6 : (DEEP <= 128) ? 7 : 8;
localparam integer CAPACITY  = DEEP + EXTRA_REG;
localparam integer USED_W    = DEEP_BITS + EXTRA_REG;
localparam integer SEQ_BITS  = (WIDTH < 32) ? WIDTH : 32;
localparam integer USED_TOL  = (EXTRA_REG && !FIFO_USED_EXACT) ? 2 : 1;

reg clk = 1'b0;
reg rst = 1'b1;
always #5 clk = ~clk;

reg  [WIDTH-1:0]  s_rx_tdata  = {WIDTH{1'b0}};
reg               s_rx_tvalid = 1'b0;
wire              s_rx_tready;
wire [WIDTH-1:0]  m_tx_tdata;
wire              m_tx_tvalid;
reg               m_tx_tready = 1'b0;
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

integer errors    = 0;
integer seed      = SEED;
integer src_prob  = 100;
integer sink_prob = 100;
reg     src_en    = 1'b0;
reg     sink_en   = 1'b0;
integer sent      = 0;
integer recv      = 0;
integer src_limit = 0;
integer used_lag  = 0;     // cycles where fifo_used < occupancy
integer vld_lag   = 0;     // consecutive cycles with data but no m_tx_tvalid

task automatic fail;
    input [8*96-1:0] msg;
    begin
        errors = errors + 1;
        if (errors <= 20)
            $display("[%0t] ERROR: %0s (occupancy %0d, fifo_used %0d)", $time, msg, sent - recv, fifo_used);
    end
endtask

function automatic [WIDTH-1:0] make_word;
    input integer seq;
    reg [WIDTH+31:0] tmp;
    integer i;
    begin
        tmp = {(WIDTH+32){1'b0}};
        tmp[SEQ_BITS-1:0] = seq[SEQ_BITS-1:0];
        for (i = SEQ_BITS; i < WIDTH; i = i + 1)
            tmp[i] = ^(seq & (32'h9E3779B9 >> (i % 31))) ^ i[0];
        make_word = tmp[WIDTH-1:0];
    end
endfunction

function automatic integer rnd100;
    input integer dummy;
    begin
        rnd100 = ($random(seed) & 32'h7fffffff) % 100;
    end
endfunction

// ---------------------------------------------------------------------------
// Monitor: everything is sampled just before the active edge
// ---------------------------------------------------------------------------
reg              prev_valid = 1'b0;
reg              prev_ready = 1'b0;
reg [WIDTH-1:0]  prev_data;
integer          occ;

always @(posedge clk) begin
    if (!rst) begin
        occ = sent - recv;

        if (occ < 0 || occ > CAPACITY)
            fail("occupancy out of range");
        if (fifo_full !== (occ == CAPACITY))
            fail("fifo_full mismatch");
        if (s_rx_tready !== !fifo_full)
            fail("s_rx_tready != !fifo_full");
        if (fifo_empty !== (occ == 0))
            fail("fifo_empty mismatch");
        if (m_tx_tvalid && occ == 0)
            fail("m_tx_tvalid without data (underflow)");
        vld_lag = (occ != 0 && !m_tx_tvalid) ? vld_lag + 1 : 0;
        if (vld_lag > EXTRA_REG)
            fail("m_tx_tvalid late");

        if (occ == 0 ? (fifo_used != 0) : (fifo_used > occ || fifo_used + USED_TOL < occ))
            fail("fifo_used out of tolerance");
        if (fifo_used < occ)
            used_lag = used_lag + 1;

        if (m_tx_tvalid && ^m_tx_tdata === 1'bx)
            fail("X on m_tx_tdata while m_tx_tvalid");
        if (prev_valid && !prev_ready && (!m_tx_tvalid || m_tx_tdata !== prev_data))
            fail("AXI-S output not stable while stalled");

        if (m_tx_tvalid && m_tx_tready) begin
            if (m_tx_tdata !== make_word(recv)) begin
                fail("data mismatch");
                if (errors <= 20)
                    $display("        expected %h got %h (word #%0d)", make_word(recv), m_tx_tdata, recv);
            end
            recv = recv + 1;
        end
        if (s_rx_tvalid && s_rx_tready)
            sent = sent + 1;

        prev_valid <= m_tx_tvalid;
        prev_ready <= m_tx_tready;
        prev_data  <= m_tx_tdata;
    end
end

// ---------------------------------------------------------------------------
// Drivers (after the monitor, on the same edge)
// ---------------------------------------------------------------------------
always @(posedge clk) begin
    #1;
    if (rst) begin
        s_rx_tvalid <= 1'b0;
        m_tx_tready <= 1'b0;
    end else begin
        if (!s_rx_tvalid || s_rx_tready_q) begin
            if (src_en && sent < src_limit && rnd100(0) < src_prob) begin
                s_rx_tvalid <= 1'b1;
                s_rx_tdata  <= make_word(sent);
            end else begin
                s_rx_tvalid <= 1'b0;
                s_rx_tdata  <= {WIDTH{1'bx}};
            end
        end
        m_tx_tready <= sink_en && rnd100(0) < sink_prob;
    end
end

// s_rx_tready as seen at the last edge (the handshake that just happened)
reg s_rx_tready_q = 1'b0;
always @(posedge clk) s_rx_tready_q <= s_rx_tready;

task automatic wait_clk;
    input integer n;
    integer i;
    begin
        for (i = 0; i < n; i = i + 1) @(posedge clk);
    end
endtask

task automatic wait_drain;
    integer i;
    begin
        i = 0;
        while ((recv != sent || s_rx_tvalid) && i < CAPACITY * 64 + 1000) begin
            @(posedge clk);
            i = i + 1;
        end
        wait_clk(4);
        if (recv != sent)
            fail("FIFO did not drain");
    end
endtask

task automatic run_phase;
    input [8*32-1:0] name;
    input integer    words;
    input integer    sp;
    input integer    kp;
    begin
        src_prob  = sp;
        sink_prob = kp;
        src_limit = sent + words;
        src_en    = 1'b1;
        sink_en   = 1'b1;
        while (sent < src_limit) @(posedge clk);
        src_en    = 1'b0;
        wait_drain;
    end
endtask

integer capacity;

initial begin
    if ($test$plusargs("vcd")) begin
        $dumpfile("tb_axis_fifo.vcd");
        $dumpvars(0, tb_axis_fifo);
    end

    wait_clk(4);
    @(posedge clk) #2 rst = 1'b0;
    wait_clk(4);

    // ---- capacity: stalled sink ------------------------------------------
    src_prob  = 100;
    src_limit = CAPACITY * 2 + 8;
    src_en    = 1'b1;
    sink_en   = 1'b0;
    wait_clk(CAPACITY * 2 + 16);
    src_en    = 1'b0;
    wait_clk(4);
    capacity  = sent;
    if (capacity != CAPACITY)
        fail("unexpected capacity");
    sink_prob = 100;
    sink_en   = 1'b1;
    wait_drain;
    sink_en   = 1'b0;

    // ---- fill / drain twice to exercise every SRL stage boundary ----------
    run_phase("fill",        CAPACITY * 3, 100,  10);
    run_phase("full_rate",   NUM_WORDS / 5, 100, 100);
    run_phase("slow_sink",   NUM_WORDS / 5, 100,  30);
    run_phase("slow_source", NUM_WORDS / 5,  30, 100);
    run_phase("random",      NUM_WORDS / 5,  60,  60);
    run_phase("bursty",      NUM_WORDS / 5,  90,  85);

    $display("WIDTH=%0d DEEP=%0d EXTRA_REG=%0d FIFO_USED_EXACT=%0d capacity=%0d sent=%0d recv=%0d used_lag_cycles=%0d errors=%0d",
             WIDTH, DEEP, EXTRA_REG, FIFO_USED_EXACT, capacity, sent, recv, used_lag, errors);
    if (errors == 0 && sent == recv)
        $display("PASS");
    else
        $display("FAIL");
    $finish;
end

initial begin
    #(20.0 * (NUM_WORDS + CAPACITY * 20) * 10);
    $display("FAIL: timeout (sent=%0d recv=%0d)", sent, recv);
    $finish;
end

endmodule

`default_nettype wire
