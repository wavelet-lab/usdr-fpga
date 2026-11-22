// SPDX-License-Identifier: CERN-OHL-P
//
// Copyright 2022-2024 Wavelet Lab
//
// USDR PROJECT
//
// Self-checking testbench for axis_shrink (WIDTH -> WIDTH/SHRINK splitter).
//
// Expected behaviour (AXI-Stream): every input word is delivered as SHRINK
// output beats, least significant slice first; the input word is consumed
// together with its last beat. Checked every cycle:
//  * data / ordering against the reference model
//  * input consumed exactly on the last beat of its word
//  * AXI-S master stability (valid/data held until accepted)
//  * no X on m_tx_tdata while m_tx_tvalid
// and at the end: every input word has been fully delivered.
`timescale 1ns / 1ps
`default_nettype none

module tb_axis_shrink;

parameter integer WIDTH     = 16;
parameter integer SHRINK    = 2;
parameter integer NUM_WORDS = 10000;   // input words
parameter integer SEED      = 1;

localparam integer OW = WIDTH / SHRINK;

reg clk = 1'b0;
reg rst = 1'b1;
always #5 clk = ~clk;

reg  [WIDTH-1:0] s_rx_tdata  = {WIDTH{1'b0}};
reg              s_rx_tvalid = 1'b0;
wire             s_rx_tready;
wire [OW-1:0]    m_tx_tdata;
wire             m_tx_tvalid;
reg              m_tx_tready = 1'b0;

axis_shrink #(.WIDTH(WIDTH), .SHRINK(SHRINK)) dut (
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
integer recv      = 0;      // output beats accepted
integer src_limit = 0;

task automatic fail;
    input [8*96-1:0] msg;
    begin
        errors = errors + 1;
        if (errors <= 20)
            $display("[%0t] ERROR: %0s (in=%0d out=%0d)", $time, msg, sent, recv);
    end
endtask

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

// expected output beat b
function automatic [OW-1:0] out_beat;
    input integer b;
    reg [WIDTH-1:0] w;
    begin
        w        = in_word(b / SHRINK);
        out_beat = w[(b % SHRINK) * OW +: OW];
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
            if (m_tx_tdata !== out_beat(recv)) begin
                fail("data mismatch");
                if (errors <= 20)
                    $display("        expected %h got %h (beat #%0d)", out_beat(recv), m_tx_tdata, recv);
            end
            recv = recv + 1;
        end
        if (s_rx_tvalid && s_rx_tready) begin
            if (recv != (sent + 1) * SHRINK)
                fail("input consumed before/after its last beat");
            sent = sent + 1;
        end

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
    input integer words;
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
        while (sent < src_limit && i < words * SHRINK * 200 + 1000) begin
            @(posedge clk);
            i = i + 1;
        end
        src_en = 1'b0;
        wait_clk(8);
        if (recv != sent * SHRINK)
            fail("input words not fully delivered");
    end
endtask

initial begin
    if ($test$plusargs("vcd")) begin
        $dumpfile("tb_axis_shrink.vcd");
        $dumpvars(0, tb_axis_shrink);
    end
    wait_clk(4);
    @(posedge clk) #2 rst = 1'b0;
    wait_clk(4);

    run_phase(NUM_WORDS / 6, 100, 100);
    run_phase(NUM_WORDS / 6,  50, 100);
    run_phase(NUM_WORDS / 6, 100,  50);
    run_phase(NUM_WORDS / 6,  60,  60);
    run_phase(NUM_WORDS / 6,  20,  90);
    run_phase(NUM_WORDS / 6,  90,  20);

    $display("WIDTH=%0d SHRINK=%0d in=%0d out=%0d errors=%0d", WIDTH, SHRINK, sent, recv, errors);
    if (errors == 0 && recv == sent * SHRINK)
        $display("PASS");
    else
        $display("FAIL");
    $finish;
end

initial begin
    #(10.0 * NUM_WORDS * SHRINK * 250 + 100000);
    $display("FAIL: timeout (in=%0d out=%0d)", sent, recv);
    $finish;
end

endmodule

`default_nettype wire
