// SPDX-License-Identifier: CERN-OHL-P
//
// Copyright 2022-2024 Wavelet Lab
//
// USDR PROJECT
//
// Self-checking testbench for axis_cc_fifo.
//
// Checks performed:
//  * data integrity / ordering (scoreboard, every word carries a sequence tag)
//  * no X on m_tx_tdata while m_tx_tvalid
//  * AXI-Stream master stability: once m_tx_tvalid is high it must stay high
//    with stable data until accepted (skipped when the configuration is
//    allowed to break this rule, see AXIS_STRICT)
//  * RAM occupancy never exceeds RAM_DEPTH and the FIFO never under-runs
//    (RAM_DEPTH = 2**$clog2(DEEP): a non power-of-two DEEP is rounded up)
//  * measured capacity with a stalled sink is within [RAM_DEPTH-2, RAM_DEPTH] (+1 for the
//    output register when DATA_PIPELINE=1)
//  * the FIFO drains completely after traffic stops
//
// All knobs are top-level parameters so the run script can sweep them with
// iverilog -P.
`timescale 1ns / 1ps
`default_nettype none

module tb_axis_cc_fifo;

parameter integer WIDTH               = 16;
parameter integer DEEP                = 16;
parameter integer DATA_PIPELINE       = 1;
parameter integer RX_READY_PIPELINE   = 1;
parameter integer RX_VALID_PIPELINE_S = 0;
parameter integer ASYNC_RESET         = 0;
// Only meaningful when the RAM is built from Xilinx primitives (no -DSYM)
parameter integer ULTRA_SCALE         = 0;

parameter real    RX_HALF_PERIOD      = 5.0;    // ns
parameter real    TX_HALF_PERIOD      = 3.7;    // ns
parameter integer NUM_WORDS           = 20000;
parameter integer SEED                = 1;

localparam integer DEEP_BITS   = $clog2(DEEP);
localparam integer RAM_DEPTH   = 1 << DEEP_BITS;
localparam integer SEQ_BITS    = (WIDTH < 32) ? WIDTH : 32;
// RX_VALID_PIPELINE_S without the output register exposes the internal valid,
// which is documented as breaking the AXI-S rule.
localparam         AXIS_STRICT = (DATA_PIPELINE != 0) || (RX_VALID_PIPELINE_S == 0);
// With RX_VALID_PIPELINE_S the read side only asserts valid when at least two
// words are stored, so the last word of a burst stays in the FIFO until the
// next word arrives. Tolerate exactly that one residual word when draining.
localparam integer RESIDUAL    = (RX_VALID_PIPELINE_S != 0) ? 1 : 0;

// --------------------------------------------------------------------------
// Clocks / resets
// --------------------------------------------------------------------------
reg rx_clk = 1'b0;
reg tx_clk = 1'b0;
reg rx_rst = 1'b1;
reg tx_rst = 1'b1;

always #(RX_HALF_PERIOD) rx_clk = ~rx_clk;
always #(TX_HALF_PERIOD) tx_clk = ~tx_clk;

// --------------------------------------------------------------------------
// DUT
// --------------------------------------------------------------------------
reg  [WIDTH-1:0] s_rx_tdata  = {WIDTH{1'b0}};
reg              s_rx_tvalid = 1'b0;
wire             s_rx_tready;

wire [WIDTH-1:0] m_tx_tdata;
wire             m_tx_tvalid;
reg              m_tx_tready = 1'b0;

axis_cc_fifo #(
    .WIDTH(WIDTH),
    .DEEP(DEEP),
    .ASYNC_RESET(ASYNC_RESET),
    .ULTRA_SCALE(ULTRA_SCALE),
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

// --------------------------------------------------------------------------
// Test control
// --------------------------------------------------------------------------
integer errors     = 0;
integer seed_rx    = SEED;
integer seed_tx    = SEED * 7 + 3;
integer src_prob   = 100;   // % probability of s_rx_tvalid per cycle
integer sink_prob  = 100;   // % probability of m_tx_tready per cycle
reg     src_en     = 1'b0;
reg     sink_en    = 1'b0;

integer sent       = 0;     // words accepted by the FIFO
integer recv       = 0;     // words delivered by the FIFO
integer src_limit  = 0;     // stop producing after this many words

task automatic fail;
    input [8*96-1:0] msg;
    begin
        errors = errors + 1;
        if (errors <= 20)
            $display("[%0t] ERROR: %0s", $time, msg);
    end
endtask

// Word payload: sequence number in the low bits, a scrambled copy above so that
// all data bits toggle for wide buses.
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

// --------------------------------------------------------------------------
// Source (rx domain)
// --------------------------------------------------------------------------
always @(posedge rx_clk) begin
    if (rx_rst) begin
        s_rx_tvalid <= 1'b0;
    end else begin
        if (s_rx_tvalid && s_rx_tready) begin
            sent = sent + 1;
        end

        // AXI-S: never drop valid / change data while waiting for ready
        if (!s_rx_tvalid || s_rx_tready) begin
            if (src_en && (sent < src_limit) && (($random(seed_rx) & 32'h7fffffff) % 100 < src_prob)) begin
                s_rx_tvalid <= 1'b1;
                s_rx_tdata  <= make_word(sent);
            end else begin
                s_rx_tvalid <= 1'b0;
                s_rx_tdata  <= {WIDTH{1'bx}};
            end
        end
    end
end

// --------------------------------------------------------------------------
// Sink + scoreboard (tx domain)
// --------------------------------------------------------------------------
reg              prev_valid = 1'b0;
reg              prev_ready = 1'b0;
reg [WIDTH-1:0]  prev_data;

always @(posedge tx_clk) begin
    if (tx_rst) begin
        m_tx_tready <= 1'b0;
        prev_valid  <= 1'b0;
        prev_ready  <= 1'b0;
    end else begin
        if (m_tx_tvalid && ^m_tx_tdata === 1'bx)
            fail("X on m_tx_tdata while m_tx_tvalid");

        if (AXIS_STRICT && prev_valid && !prev_ready) begin
            if (!m_tx_tvalid)
                fail("m_tx_tvalid dropped without handshake");
            else if (m_tx_tdata !== prev_data)
                fail("m_tx_tdata changed while stalled");
        end

        if (m_tx_tvalid && m_tx_tready) begin
            if (recv >= sent)
                fail("FIFO produced a word that was never written (underflow)");
            if (m_tx_tdata !== make_word(recv)) begin
                fail("data mismatch");
                if (errors <= 20)
                    $display("        expected %h got %h (word #%0d)", make_word(recv), m_tx_tdata, recv);
            end
            recv = recv + 1;
        end

        prev_valid <= m_tx_tvalid;
        prev_ready <= m_tx_tready;
        prev_data  <= m_tx_tdata;

        m_tx_tready <= sink_en && (($random(seed_tx) & 32'h7fffffff) % 100 < sink_prob);
    end
end

// --------------------------------------------------------------------------
// Occupancy monitor (white-box, sampled on the faster of the two clocks)
// --------------------------------------------------------------------------
wire [DEEP_BITS:0] ram_used = dut.rclk_rx_addr - dut.tclk_tx_addr;

always @(rx_clk or tx_clk) begin
    if (!rx_rst && !tx_rst) begin
        #0.01;
        if (ram_used > RAM_DEPTH)
            fail("RAM occupancy exceeds RAM_DEPTH (overflow)");
    end
end

// --------------------------------------------------------------------------
// Helpers
// --------------------------------------------------------------------------
task automatic wait_rx;
    input integer n;
    integer i;
    begin
        for (i = 0; i < n; i = i + 1) @(posedge rx_clk);
    end
endtask

task automatic wait_drain;
    input integer timeout_cycles;
    integer i;
    begin
        i = 0;
        while ((recv + RESIDUAL < sent || s_rx_tvalid) && i < timeout_cycles) begin
            @(posedge tx_clk);
            i = i + 1;
        end
        // give a held-back residual word a chance to (wrongly) leak out
        for (i = 0; i < 16; i = i + 1) @(posedge tx_clk);
        if (recv + RESIDUAL < sent || recv > sent)
            fail("FIFO did not drain");
    end
endtask

task automatic run_phase;
    input [8*32-1:0] name;
    input integer    words;
    input integer    sp;
    input integer    kp;
    begin
        $display("[%0t] phase %0s: %0d words, src %0d%%, sink %0d%%", $time, name, words, sp, kp);
        src_prob  = sp;
        sink_prob = kp;
        src_limit = sent + words;
        src_en    = 1'b1;
        sink_en   = 1'b1;
        while (sent < src_limit) @(posedge rx_clk);
        src_en    = 1'b0;
        wait_drain(DEEP * 64 + 1000);
    end
endtask

integer capacity;
integer cap_min;
integer cap_max;

initial begin
    if ($test$plusargs("vcd")) begin
        $dumpfile("tb_axis_cc_fifo.vcd");
        $dumpvars(0, tb_axis_cc_fifo);
    end

    $display("axis_cc_fifo TB: WIDTH=%0d DEEP=%0d DATA_PIPELINE=%0d RX_READY_PIPELINE=%0d RX_VALID_PIPELINE_S=%0d ASYNC_RESET=%0d ULTRA_SCALE=%0d RAM_DEPTH=%0d rx=%0.2fns tx=%0.2fns",
             WIDTH, DEEP, DATA_PIPELINE, RX_READY_PIPELINE, RX_VALID_PIPELINE_S, ASYNC_RESET, ULTRA_SCALE, RAM_DEPTH,
             2.0 * RX_HALF_PERIOD, 2.0 * TX_HALF_PERIOD);

    // Reset both domains
    rx_rst = 1'b1;
    tx_rst = 1'b1;
    wait_rx(8);
    @(posedge rx_clk) rx_rst <= 1'b0;
    @(posedge tx_clk) tx_rst <= 1'b0;
    wait_rx(8);

    if (s_rx_tready !== 1'b1)
        fail("s_rx_tready not asserted after reset on an empty FIFO");
    if (m_tx_tvalid !== 1'b0)
        fail("m_tx_tvalid asserted after reset on an empty FIFO");

    // ---- Capacity: stalled sink, push until ready drops -------------------
    src_prob  = 100;
    src_limit = RAM_DEPTH * 4;
    src_en    = 1'b1;
    sink_en   = 1'b0;
    wait_rx(RAM_DEPTH * 4 + 32);
    src_en    = 1'b0;
    wait_rx(8);
    capacity  = sent;
    cap_max   = RAM_DEPTH + DATA_PIPELINE;
    cap_min   = RAM_DEPTH - 2 + DATA_PIPELINE;
    $display("[%0t] capacity with stalled sink: %0d words (expected %0d..%0d)", $time, capacity, cap_min, cap_max);
    if (capacity > cap_max || capacity < cap_min)
        fail("unexpected FIFO capacity");
    if (s_rx_tready !== 1'b0)
        fail("s_rx_tready asserted while FIFO is full");
    if (m_tx_tvalid !== 1'b1)
        fail("m_tx_tvalid not asserted while FIFO is full");
    sink_prob = 100;
    sink_en   = 1'b1;
    wait_drain(DEEP * 64 + 1000);
    sink_en   = 1'b0;

    // ---- Traffic mixes -----------------------------------------------------
    run_phase("full_rate",      NUM_WORDS / 5, 100, 100);
    run_phase("slow_sink",      NUM_WORDS / 5, 100,  30);
    run_phase("slow_source",    NUM_WORDS / 5,  30, 100);
    run_phase("random",         NUM_WORDS / 5,  60,  60);
    run_phase("bursty",         NUM_WORDS / 5,  90,  85);

    wait_rx(32);
    if (m_tx_tvalid !== 1'b0)
        fail("m_tx_tvalid asserted on an empty FIFO after drain");

    $display("[%0t] sent=%0d recv=%0d errors=%0d", $time, sent, recv, errors);
    if (errors == 0 && recv <= sent && recv + RESIDUAL >= sent)
        $display("PASS");
    else
        $display("FAIL");
    $finish;
end

// Global watchdog
initial begin
    #(1.0 * (NUM_WORDS + DEEP * 100) * 400 * (RX_HALF_PERIOD + TX_HALF_PERIOD));
    $display("FAIL: timeout (sent=%0d recv=%0d)", sent, recv);
    $finish;
end

endmodule

`default_nettype wire
