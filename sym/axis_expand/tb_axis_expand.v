// SPDX-License-Identifier: CERN-OHL-P
//
// Copyright 2022-2024 Wavelet Lab
//
// USDR PROJECT
//
// Self-checking testbench for axis_expand (WIDTH -> EXPAND*WIDTH packer).
//
// Expected behaviour (AXI-Stream): every EXPAND consecutive input words are
// delivered as one output word, first input word in the least significant
// slice. Checked every cycle:
//  * data / ordering against the reference model
//  * each output word is transferred exactly once (no duplicates, no extra
//    words): output handshakes <= complete groups received
//  * AXI-S master stability (valid/data held until accepted)
//  * no X on m_tx_tdata while m_tx_tvalid
// and at the end: every complete group has been delivered.
`timescale 1ns / 1ps
`default_nettype none

module tb_axis_expand;

parameter integer WIDTH     = 8;
parameter integer EXPAND    = 2;
parameter integer NUM_WORDS = 20000;   // input words
parameter integer SEED      = 1;

localparam integer OW = WIDTH * EXPAND;

reg clk = 1'b0;
reg rst = 1'b1;
always #5 clk = ~clk;

reg  [WIDTH-1:0] s_rx_tdata  = {WIDTH{1'b0}};
reg              s_rx_tvalid = 1'b0;
wire             s_rx_tready;
wire [OW-1:0]    m_tx_tdata;
wire             m_tx_tvalid;
reg              m_tx_tready = 1'b0;

axis_expand #(.WIDTH(WIDTH), .EXPAND(EXPAND)) dut (
    .clk(clk), .rst(rst),
    .s_rx_tdata(s_rx_tdata), .s_rx_tvalid(s_rx_tvalid), .s_rx_tready(s_rx_tready),
    .m_tx_tdata(m_tx_tdata), .m_tx_tvalid(m_tx_tvalid), .m_tx_tready(m_tx_tready)
);

integer errors    = 0;
integer seed      = SEED;
integer src_prob  = 100;
integer sink_prob = 100;
reg     src_en    = 1'b0;
reg     sink_en   = 1'b0;
integer sent      = 0;      // input words accepted
integer recv      = 0;      // output words accepted
integer src_limit = 0;

task automatic fail;
    input [8*96-1:0] msg;
    begin
        errors = errors + 1;
        if (errors <= 20)
            $display("[%0t] ERROR: %0s (in=%0d out=%0d)", $time, msg, sent, recv);
    end
endtask

// input word n
function automatic [WIDTH-1:0] in_word;
    input integer n;
    integer i;
    reg [31:0] h;
    begin
        h = n * 32'h9E3779B1 + 32'h7F4A7C15;
        for (i = 0; i < WIDTH; i = i + 1)
            in_word[i] = h[i % 32] ^ (i >= 32 ? n[i % 7] : 1'b0);
    end
endfunction

// expected output word k
function automatic [OW-1:0] out_word;
    input integer k;
    integer j;
    begin
        for (j = 0; j < EXPAND; j = j + 1)
            out_word[j * WIDTH +: WIDTH] = in_word(k * EXPAND + j);
    end
endfunction

function automatic integer rnd100;
    input integer dummy;
    begin
        rnd100 = ($random(seed) & 32'h7fffffff) % 100;
    end
endfunction

// ---------------------------------------------------------------------------
// Monitor (samples before the edge)
// ---------------------------------------------------------------------------
reg          prev_valid = 1'b0;
reg          prev_ready = 1'b0;
reg [OW-1:0] prev_data;

always @(posedge clk) begin
    if (!rst) begin
        if (m_tx_tvalid && ^m_tx_tdata === 1'bx)
            fail("X on m_tx_tdata while m_tx_tvalid");
        if (prev_valid && !prev_ready && (!m_tx_tvalid || m_tx_tdata !== prev_data))
            fail("AXI-S output not stable while stalled");

        if (m_tx_tvalid && m_tx_tready) begin
            if ((recv + 1) * EXPAND > sent)
                fail("output word transferred before its inputs (duplicate/extra word)");
            else if (m_tx_tdata !== out_word(recv)) begin
                fail("data mismatch");
                if (errors <= 20)
                    $display("        expected %h got %h (word #%0d)", out_word(recv), m_tx_tdata, recv);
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
// Drivers (AXI-S compliant source: data held until accepted)
// ---------------------------------------------------------------------------
reg s_rx_tready_q = 1'b0;
always @(posedge clk) s_rx_tready_q <= s_rx_tready;

always @(posedge clk) begin
    #1;
    if (rst) begin
        s_rx_tvalid <= 1'b0;
        m_tx_tready <= 1'b0;
    end else begin
        if (!s_rx_tvalid || s_rx_tready_q) begin
            if (src_en && sent < src_limit && rnd100(0) < src_prob) begin
                s_rx_tvalid <= 1'b1;
                s_rx_tdata  <= in_word(sent);
            end else begin
                s_rx_tvalid <= 1'b0;
                s_rx_tdata  <= {WIDTH{1'bx}};
            end
        end
        m_tx_tready <= sink_en && rnd100(0) < sink_prob;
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
    input integer words;     // multiple of EXPAND
    input integer sp;
    input integer kp;
    integer i;
    begin
        src_prob  = sp;
        sink_prob = kp;
        src_limit = sent + words;
        src_en    = 1'b1;
        sink_en   = 1'b1;
        i = 0;
        while ((sent < src_limit || recv * EXPAND < sent) && i < words * 200 + 1000) begin
            @(posedge clk);
            i = i + 1;
        end
        src_en = 1'b0;
        wait_clk(8);
        if (recv * EXPAND != sent)
            fail("complete groups not delivered");
    end
endtask

localparam integer PHASE = (NUM_WORDS / 6 / EXPAND) * EXPAND;

initial begin
    if ($test$plusargs("vcd")) begin
        $dumpfile("tb_axis_expand.vcd");
        $dumpvars(0, tb_axis_expand);
    end
    wait_clk(4);
    @(posedge clk) #2 rst = 1'b0;
    wait_clk(4);

    run_phase(PHASE, 100, 100);   // continuous source, sink always ready
    run_phase(PHASE,  50, 100);   // source with gaps, sink always ready
    run_phase(PHASE, 100,  50);   // back-pressure
    run_phase(PHASE,  60,  60);
    run_phase(PHASE,  20,  90);
    run_phase(PHASE,  90,  20);

    $display("WIDTH=%0d EXPAND=%0d in=%0d out=%0d errors=%0d", WIDTH, EXPAND, sent, recv, errors);
    if (errors == 0 && recv * EXPAND == sent)
        $display("PASS");
    else
        $display("FAIL");
    $finish;
end

initial begin
    #(10.0 * NUM_WORDS * 250 + 100000);
    $display("FAIL: timeout (in=%0d out=%0d)", sent, recv);
    $finish;
end

endmodule

`default_nettype wire
